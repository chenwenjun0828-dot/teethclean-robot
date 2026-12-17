"""Chapter 3 external baselines on the same day split as outputs/fusion_v2.

day1+day2 train, day3 selects the checkpoint and fits temperature (RA-PoE only)
plus the alpha=0.05 conformal quantile. day4 is never used for fitting.
Standard TMC is the existing independent four-view Dirichlet model without
Shafer discount; its numbers are copied from outputs/fusion_v2 rather than
retrained. This script does not modify evidential_fusion.py or conformal.py.
"""
from __future__ import annotations

import argparse
import gc
import json
import math
import sys
import time
import traceback
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "multimodal_perception"))

from async_session_dataset import AsyncSessionDataset, build_mel_filterbank
from conformal import fit_threshold, summarize
from diagnose_v2 import class_recall, confusion, ece, f1_per_class, slice_scores, window_quality
from evidential_fusion import MOD_SLICES, _masked_mean, _window_rho
from fusion_model import AudioLogMelEncoder, ForceTCNEncoder, VisualEncoder
from train_eval_benchmark import set_seed
from train_fusion_v2 import fmt

N_CLASSES = 4
LOG_C = math.log(N_CLASSES)
CITED_NAMES = ("v1 concat + 在线 ρ̂", "v2-hybrid 无折扣", "v2-hybrid 在线 ρ̂")
TMC_SOURCE = "v2 无折扣"
TMC_NAME = "Standard TMC"
STEP_MS = 40.0


def normalized_entropy(probs: torch.Tensor) -> torch.Tensor:
    clipped = probs.clamp_min(1e-8)
    return -(clipped * clipped.log()).sum(-1) / LOG_C


class _ModalityTrunk(nn.Module):
    """Same three encoders and geometry MLP as EvidentialFusion. No joint attention."""

    def __init__(self, d_model: int = 128):
        super().__init__()
        self.vis_enc = VisualEncoder(d_model)
        self.force_enc = ForceTCNEncoder(10, d_model)
        self.audio_enc = AudioLogMelEncoder(96, d_model)
        self.geom_mlp = nn.Sequential(
            nn.Linear(6, d_model),
            nn.LayerNorm(d_model),
            nn.ReLU(inplace=True),
            nn.Linear(d_model, d_model),
        )

    def pooled(self, vis_imgs, force_seq, audio_mel, geom_prior, reliabilities, valid_mask):
        tokens = {
            "v": self.vis_enc(vis_imgs),
            "f": self.force_enc(force_seq),
            "a": self.audio_enc(audio_mel),
        }
        features, rhos = {}, {}
        for name, sl in MOD_SLICES.items():
            features[name] = _masked_mean(tokens[name], valid_mask[:, sl])
            rhos[name] = _window_rho(reliabilities[:, sl], valid_mask[:, sl])
        features["g"] = self.geom_mlp(geom_prior)
        rhos["g"] = torch.ones(vis_imgs.shape[0], device=vis_imgs.device, dtype=features["g"].dtype)
        return features, rhos


class _LogitHead(nn.Module):
    def __init__(self, d_in: int, d_hidden: int, n_classes: int, dropout: float):
        super().__init__()
        self.net = nn.Sequential(
            nn.LayerNorm(d_in),
            nn.Linear(d_in, d_hidden),
            nn.ReLU(inplace=True),
            nn.Dropout(dropout),
            nn.Linear(d_hidden, n_classes),
        )

    def forward(self, z: torch.Tensor) -> torch.Tensor:
        return self.net(z)


class ReliabilityAwarePoE(nn.Module):
    """Per-modality softmax experts, fused by an online-rho weighted product."""

    def __init__(self, d_model: int = 128, n_classes: int = N_CLASSES):
        super().__init__()
        self.trunk = _ModalityTrunk(d_model)
        self.heads = nn.ModuleDict({name: _LogitHead(d_model, d_model, n_classes, 0.0) for name in ("v", "f", "a", "g")})
        self.register_buffer("temperature", torch.tensor(1.0))

    def fused_logits(self, vis_imgs, force_seq, audio_mel, geom_prior, token_ages, event_scores, reliabilities, valid_mask):
        del token_ages, event_scores
        features, rhos = self.trunk.pooled(vis_imgs, force_seq, audio_mel, geom_prior, reliabilities, valid_mask)
        fused = features["g"].new_zeros(vis_imgs.shape[0], N_CLASSES)
        for name in ("v", "f", "a", "g"):
            weight = rhos[name].view(-1, 1).clamp(0.0, 1.0)
            fused = fused + weight * F.log_softmax(self.heads[name](features[name]), dim=-1)
        return fused / self.temperature.clamp_min(1e-3)

    def forward(self, *inputs):
        logits = self.fused_logits(*inputs)
        probs = torch.softmax(logits, dim=-1)
        return {"logits": logits, "probs": probs, "u": normalized_entropy(probs)}


class DecoupledSoftmax(nn.Module):
    """Concatenated modality embeddings and one softmax head. Dropout is optional."""

    def __init__(self, d_model: int = 128, n_classes: int = N_CLASSES, dropout: float = 0.0):
        super().__init__()
        self.trunk = _ModalityTrunk(d_model)
        self.drop = nn.Dropout(dropout)
        self.head = _LogitHead(d_model * 4, d_model, n_classes, dropout)

    def forward(self, vis_imgs, force_seq, audio_mel, geom_prior, token_ages, event_scores, reliabilities, valid_mask):
        del token_ages, event_scores
        features, _rhos = self.trunk.pooled(vis_imgs, force_seq, audio_mel, geom_prior, reliabilities, valid_mask)
        parts = [self.drop(features[name]) for name in ("v", "f", "a", "g")]
        logits = self.head(torch.cat(parts, dim=-1))
        probs = torch.softmax(logits, dim=-1)
        return {"logits": logits, "probs": probs, "u": normalized_entropy(probs)}


def loaders(cache, root, days, reliability, shuffle):
    key = (tuple(days), reliability)
    if key not in cache:
        cache[key] = AsyncSessionDataset([root / d for d in days], stride_steps=2, reliability=reliability)
    return DataLoader(cache[key], batch_size=32, shuffle=shuffle), cache[key]


def macro_f1(y, pred):
    return float(np.mean(f1_per_class(confusion(y, pred))))


def enable_dropout_only(model):
    """Keep BatchNorm on its eval statistics and leave Dropout sampling."""
    model.eval()
    for module in model.modules():
        if isinstance(module, nn.Dropout):
            module.train()


def pack_result(probs, u, y):
    prob = torch.cat(probs).numpy()
    pred = prob.argmax(axis=1)
    return {
        "y": torch.cat(y).numpy(),
        "pred": pred,
        "prob": prob,
        "conf": prob.max(axis=1),
        "u": torch.cat(u).numpy(),
    }


def collect_single(model, loader, device):
    model.eval()
    probs, us, ys = [], [], []
    with torch.no_grad():
        for batch in loader:
            *inputs, y = [x.to(device) for x in batch]
            out = model(*inputs)
            probs.append(out["probs"].cpu())
            us.append(out["u"].detach().cpu())
            ys.append(y.cpu())
    return pack_result(probs, us, ys)


def collect_mc(model, loader, device, passes):
    probs, us, ys = [], [], []
    with torch.no_grad():
        for batch in loader:
            *inputs, y = [x.to(device) for x in batch]
            enable_dropout_only(model)
            samples = [model(*inputs)["probs"] for _ in range(passes)]
            mean = torch.stack(samples, dim=0).mean(0)
            probs.append(mean.cpu())
            us.append(normalized_entropy(mean).cpu())
            ys.append(y.cpu())
    return pack_result(probs, us, ys)


def collect_ensemble(models, loader, device):
    for model in models:
        model.eval()
    probs, us, ys = [], [], []
    with torch.no_grad():
        for batch in loader:
            *inputs, y = [x.to(device) for x in batch]
            samples = [model(*inputs)["probs"] for model in models]
            mean = torch.stack(samples, dim=0).mean(0)
            probs.append(mean.cpu())
            us.append(normalized_entropy(mean).cpu())
            ys.append(y.cpu())
    return pack_result(probs, us, ys)


def fit_softmax_temperature(model, loader, device):
    model.temperature.fill_(1.0)
    model.eval()
    logits, labels = [], []
    with torch.no_grad():
        for batch in loader:
            *inputs, y = [x.to(device) for x in batch]
            logits.append(model.fused_logits(*inputs).cpu())
            labels.append(y.cpu())
    fused = torch.cat(logits)
    y = torch.cat(labels).numpy()
    grid = np.unique(np.concatenate([np.geomspace(0.25, 4.0, 33), [1.0]]))
    best_t, best_ece = 1.0, float("inf")
    for temperature in grid:
        prob = torch.softmax(fused / float(temperature), dim=-1).numpy()
        score = ece(prob.max(axis=1), prob.argmax(axis=1) == y)
        if score < best_ece:
            best_ece, best_t = score, float(temperature)
    model.temperature.fill_(best_t)
    return best_t, best_ece


def train_epochs(model, train_loader, val_loader, device, epochs, log_prefix):
    opt = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)
    best_f1, best_state = -1.0, None
    for epoch in range(epochs):
        model.train()
        for batch in train_loader:
            *inputs, y = [x.to(device) for x in batch]
            opt.zero_grad()
            loss = F.cross_entropy(model(*inputs)["logits"], y, label_smoothing=0.05)
            loss.backward()
            opt.step()
        scored = collect_single(model, val_loader, device)
        score = macro_f1(scored["y"], scored["pred"])
        print(f"{log_prefix} epoch {epoch + 1}/{epochs} val F1={score:.3f}", flush=True)
        if score > best_f1:
            best_f1 = score
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
    model.load_state_dict(best_state)
    return model, best_f1


def release(*objects):
    for obj in objects:
        del obj
    gc.collect()
    if torch.cuda.is_available():
        torch.cuda.empty_cache()


def build_hazard_dataset(sess_dir):
    ds = AsyncSessionDataset.__new__(AsyncSessionDataset)
    ds.window_s, ds.max_age_s, ds.reliability = 0.40, 0.45, "estimate"
    ds.mel_fb = build_mel_filterbank()
    ds.sessions = [ds._load_session(sess_dir)]
    sess = ds.sessions[0]
    valid = np.where(sess["t_lbl"] >= sess["t0"] + 0.40)[0]
    ds.index_map = [(0, int(k)) for k in valid]
    return ds, sess, valid


def hazard_misses(collect_fn, root, device):
    delays, missed = [], 0
    for sess_dir in sorted((root / "day4").glob("session_*")):
        hazards = json.loads((sess_dir / "meta.json").read_text(encoding="utf-8"))["hazards"]
        ds, sess, valid = build_hazard_dataset(sess_dir)
        pred = collect_fn(DataLoader(ds, batch_size=64, shuffle=False), device)["pred"]
        t_rel = sess["t_lbl"][valid] - sess["t0"]
        for hazard in hazards:
            alarm = (t_rel >= hazard["onset"]) & (t_rel <= hazard["end"]) & (pred == 3)
            if alarm.any():
                delays.append(float(t_rel[alarm][0] - hazard["onset"]))
            else:
                missed += 1
    n = len(delays) + missed
    return {
        "n": n,
        "missed": missed,
        "delay_p50_ms": 1000 * float(np.median(delays)) if delays else float("nan"),
    }


def latency_ms(call):
    for _ in range(10):
        call()
    torch.cuda.synchronize()
    samples = []
    for _ in range(30):
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        call()
        torch.cuda.synchronize()
        samples.append((time.perf_counter() - t0) * 1000.0)
    return float(np.median(samples))


def first_window(loader, device):
    batch = next(iter(loader))
    return [x[:1].to(device) for x in batch[:-1]]


def latency_single(model, loader, device):
    inputs = first_window(loader, device)
    model.eval()

    def call():
        with torch.no_grad():
            model(*inputs)

    return latency_ms(call)


def latency_mc(model, loader, device, passes):
    inputs = first_window(loader, device)

    def call():
        with torch.no_grad():
            enable_dropout_only(model)
            for _ in range(passes):
                model(*inputs)

    return latency_ms(call)


def latency_ensemble(models, loader, device):
    inputs = first_window(loader, device)
    for model in models:
        model.eval()

    def call():
        with torch.no_grad():
            for model in models:
                model(*inputs)

    return latency_ms(call)


def mean_u(u, mask):
    if int(np.sum(mask)) == 0:
        return float("nan")
    return float(np.mean(u[mask]))


def jitter(pred, session_ids):
    rates = []
    for sid in np.unique(session_ids):
        seq = pred[session_ids == sid]
        if len(seq) > 1:
            rates.append(float((seq[1:] != seq[:-1]).mean()))
    return float(np.mean(rates)) if rates else float("nan")


def evaluate_scored(test, val, test_ds, oracle_ds, hazard, latency, u_definition):
    q = window_quality(oracle_ds)
    clean = np.min(np.stack([q[m] for m in "vfa"]), axis=0) > 0.9
    fail = {m: q[m] < 0.35 for m in "vfa"}
    degraded = np.any(np.stack([fail[m] for m in "vfa"]), axis=0)
    y, pred, prob, conf, u = test["y"], test["pred"], test["prob"], test["conf"], test["u"]
    cm = confusion(y, pred)
    q_hat = fit_threshold(val["prob"], val["y"], alpha=0.05)
    sessions = np.array([test_ds.index_map[i][0] for i in range(len(test_ds))])
    return {
        "test_f1": float(np.mean(f1_per_class(cm))),
        "s3_f1": f1_per_class(cm)[3],
        "s3_recall": class_recall(cm)[3],
        "f1_clean": slice_scores(y, pred, clean)["f1"],
        "fail": {m: slice_scores(y, pred, fail[m]) for m in "vfa"},
        "ece": ece(conf, y == pred),
        "u_definition": u_definition,
        "u_clean": mean_u(u, clean),
        "u_degraded": mean_u(u, degraded),
        "u_fail": {m: mean_u(u, fail[m]) for m in "vfa"},
        "conformal": summarize(prob, y, q_hat),
        "jitter": jitter(pred, sessions),
        "latency_ms": float(latency),
        "hazard": hazard,
        "n_test": int(len(y)),
        "n_clean": int(clean.sum()),
    }


def jsonable(value):
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    return value


def load_cited(path):
    payload = json.loads(path.read_text(encoding="utf-8"))
    source = payload["results"]
    cited = {name: source[name] for name in CITED_NAMES}
    cited[TMC_NAME] = source[TMC_SOURCE]
    return cited, {
        "matches_v2_undiscounted": True,
        "source_config": TMC_SOURCE,
        "source_file": str(path),
        "architecture": (
            "EvidentialFusion(use_reliability=False, fusion='independent', kl_scale=1.0)："
            "视觉、力觉、声学、几何四路各自输出 4 类 Dirichlet 证据，rho 固定为 1，"
            "无跨模态联合证据头，按 DS 规则合成。输入仍是 estimate 的 52 个感官 Token 与 6 维几何，"
            "但在线 rho 不参与折扣。day3 只做选模和 alpha=0.05 保形分位，不做证据温度缩放。"
            "这与 train_fusion_v2.py 里的 v2 无折扣 是同一配置，本表直接引用其三个种子，不再重训。"
        ),
    }


def amplification(row):
    clean, failed = row["u_clean"], row["u_degraded"]
    if not np.isfinite(clean) or clean == 0 or not np.isfinite(failed):
        return float("nan")
    return float(failed / clean)


def within_step(rows):
    values = np.asarray([r["latency_ms"] for r in rows], dtype=float)
    return "是" if len(values) and np.all(values < STEP_MS) else "否"


def render(results, tmc_note):
    order = [
        "v1 concat + 在线 ρ̂",
        "v2-hybrid 无折扣",
        "v2-hybrid 在线 ρ̂",
        TMC_NAME,
        "RA-PoE / Gated Softmax",
        "MC Dropout",
        "Deep Ensembles",
    ]
    lines = [
        "# 第 3 章外部基线",
        "",
        "day1+day2 训练，day3 选模。温度缩放只用于 RA-PoE，网格与 fusion_v2 的证据温度相同，按 day3 ECE 选取。",
        "α=0.05 的保形分位数只在 day3 上拟合。day4 只做测试。12 epoch，种子 42/43/44，标准差 ddof=1。",
        "失效窗是该模态 Oracle 窗口均值 < 0.35。清洁窗是三个 Oracle 都 > 0.9。事件漏报是 day4 危险段内没有 argmax=S3 的次数，分母是危险段总数。",
        "u 的定义不能横比绝对值：v1 是 `1 - max P`；Standard TMC 与两行 v2-hybrid 是融合 Dirichlet 质量 `u_fused`；",
        "RA-PoE、MC Dropout 和 Deep Ensembles 是归一化预测熵 `H(P)/ln 4`。放大倍数是每个种子的 `u 失效 / u 清洁`，u 失效指任一模态失效窗。",
        "延迟是单窗中位数。MC Dropout 把 T=10 次 Dropout 前向算进同一次计时；Deep Ensembles 把 M=3 个成员的串联前向算进同一次计时。步长约束是 40 ms。",
        "",
        "## Standard TMC 与 v2 无折扣",
        "",
        tmc_note["architecture"],
        "",
        "## 分类与退化鲁棒性",
        "",
        "| 配置 | Macro-F1 | S3 F1 | S3 召回 | 漏报 | q_V F1 | q_F F1 | q_A F1 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name in order:
        rows = list(results.get(name, {}).values())
        if not rows:
            continue
        cells = [
            fmt([r["test_f1"] for r in rows]),
            fmt([r["s3_f1"] for r in rows]),
            fmt([r["s3_recall"] for r in rows]),
            fmt([r["hazard"]["missed"] for r in rows], 2) + f" / {rows[0]['hazard']['n']}",
            fmt([r["fail"]["v"]["f1"] for r in rows]),
            fmt([r["fail"]["f"]["f1"] for r in rows]),
            fmt([r["fail"]["a"]["f1"] for r in rows]),
        ]
        lines.append("| " + name + " | " + " | ".join(cells) + " |")
    lines += [
        "",
        "## 不确定性、校准与实时性",
        "",
        "| 配置 | ECE | u 清洁 | u 失效 | 放大 | 覆盖率 | S3 风险召回 | S3 误报率 | 跳变率 | 延迟 ms | <40 ms |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name in order:
        rows = list(results.get(name, {}).values())
        if not rows:
            continue
        cells = [
            fmt([r["ece"] for r in rows]),
            fmt([r["u_clean"] for r in rows]),
            fmt([r["u_degraded"] for r in rows]),
            fmt([amplification(r) for r in rows], 2),
            fmt([r["conformal"]["coverage"] for r in rows]),
            fmt([r["conformal"]["s3_risk_recall"] for r in rows]),
            fmt([r["conformal"]["s3_false_alarm"] for r in rows]),
            fmt([r["jitter"] for r in rows]),
            fmt([r["latency_ms"] for r in rows], 2),
            within_step(rows),
        ]
        lines.append("| " + name + " | " + " | ".join(cells) + " |")
    lines += [
        "",
        "## 协议",
        "",
        "RA-PoE / Gated Softmax：三路编码器和几何 MLP 与证据模型相同。每路一个 Softmax 头，融合对数概率是 `Σ ρ_m log p_m`，几何专家权重为 1。没有 Dirichlet 证据，也没有 Shafer 折扣。",
        "MC Dropout：同一套解耦拼接主干，Dropout p=0.2。选模时关闭 Dropout。day3 保形分位和 day4 指标用 T=10 次随机前向的均值概率。BatchNorm 保持 eval 统计量。",
        "Deep Ensembles：每个种子独立训练 M=3 个不同初始化的解耦拼接网络，成员种子是 `seed + 100 * m`（m=0,1,2）。推理取三成员 Softmax 均值。",
        "v1、两行 v2-hybrid 和 Standard TMC 的数字来自 `outputs/fusion_v2/results.json`，指标函数与本次新跑的行相同。",
        "",
    ]
    return "\n".join(lines)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data_dir", type=Path, default=ROOT / "data" / "multimodal_sessions_v2")
    parser.add_argument("--fusion_v2", type=Path, default=ROOT / "outputs" / "fusion_v2" / "results.json")
    parser.add_argument("--out", type=Path, default=ROOT / "outputs" / "baselines_ch3")
    parser.add_argument("--epochs", type=int, default=12)
    parser.add_argument("--seeds", type=int, nargs="+", default=[42, 43, 44])
    parser.add_argument("--mc_passes", type=int, default=10)
    parser.add_argument("--ensemble_size", type=int, default=3)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if not torch.cuda.is_available():
        raise SystemExit("需要 CUDA")
    device = torch.device("cuda")
    args.out.mkdir(parents=True, exist_ok=True)
    result_path = args.out / "results.json"
    cited, tmc_note = load_cited(args.fusion_v2)
    stored = {}
    if result_path.exists():
        stored = json.loads(result_path.read_text(encoding="utf-8")).get("results", {})
    results = dict(stored)
    results.update(cited)
    cache = {}
    print(f"device={torch.cuda.get_device_name(0)} data={args.data_dir}", flush=True)

    def dump():
        payload = {
            "data_dir": str(args.data_dir),
            "epochs": args.epochs,
            "seeds": args.seeds,
            "tmc": tmc_note,
            "results": jsonable(results),
        }
        result_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        (args.out / "summary.md").write_text(render(results, tmc_note), encoding="utf-8")

    dump()
    train_plan = [
        {"name": "RA-PoE / Gated Softmax", "kind": "poe"},
        {"name": "MC Dropout", "kind": "mc"},
        {"name": "Deep Ensembles", "kind": "ensemble"},
    ]
    try:
        for seed in args.seeds:
            for cfg in train_plan:
                name = cfg["name"]
                if str(seed) in results.get(name, {}):
                    print(f"[seed {seed}] skip {name}", flush=True)
                    continue
                print(f"[seed {seed}] start {name}", flush=True)
                set_seed(seed)
                train_loader, _ = loaders(cache, args.data_dir, ["day1", "day2"], "estimate", True)
                val_loader, _ = loaders(cache, args.data_dir, ["day3"], "estimate", False)
                test_loader, test_ds = loaders(cache, args.data_dir, ["day4"], "estimate", False)
                _, oracle_ds = loaders(cache, args.data_dir, ["day4"], "oracle", False)
                temperature = 1.0
                if cfg["kind"] == "poe":
                    model = ReliabilityAwarePoE().to(device)
                    model, val_f1 = train_epochs(model, train_loader, val_loader, device, args.epochs, f"[seed {seed}] {name}")
                    temperature, val_ece = fit_softmax_temperature(model, val_loader, device)
                    print(f"[seed {seed}] {name} temperature={temperature:.3f} val ECE={val_ece:.3f}", flush=True)
                    test = collect_single(model, test_loader, device)
                    val = collect_single(model, val_loader, device)
                    hazard = hazard_misses(lambda loader, dev: collect_single(model, loader, dev), args.data_dir, device)
                    latency = latency_single(model, test_loader, device)
                    row = evaluate_scored(test, val, test_ds, oracle_ds, hazard, latency, "H(P)/ln 4")
                    row["latency_protocol"] = "单次前向"
                    release(model)
                elif cfg["kind"] == "mc":
                    model = DecoupledSoftmax(dropout=0.2).to(device)
                    model, val_f1 = train_epochs(model, train_loader, val_loader, device, args.epochs, f"[seed {seed}] {name}")
                    test = collect_mc(model, test_loader, device, args.mc_passes)
                    val = collect_mc(model, val_loader, device, args.mc_passes)
                    hazard = hazard_misses(
                        lambda loader, dev: collect_mc(model, loader, dev, args.mc_passes),
                        args.data_dir,
                        device,
                    )
                    latency = latency_mc(model, test_loader, device, args.mc_passes)
                    row = evaluate_scored(test, val, test_ds, oracle_ds, hazard, latency, "H(P)/ln 4")
                    row["latency_protocol"] = f"T={args.mc_passes} 次 Dropout 前向合计"
                    row["mc_passes"] = args.mc_passes
                    release(model)
                else:
                    members = []
                    val_f1s = []
                    for member in range(args.ensemble_size):
                        member_seed = seed + 100 * member
                        set_seed(member_seed)
                        model = DecoupledSoftmax(dropout=0.0).to(device)
                        prefix = f"[seed {seed}] {name} m{member} init {member_seed}"
                        model, member_f1 = train_epochs(model, train_loader, val_loader, device, args.epochs, prefix)
                        members.append({k: v.detach().cpu().clone() for k, v in model.state_dict().items()})
                        val_f1s.append(member_f1)
                        release(model)
                    loaded = []
                    for state in members:
                        model = DecoupledSoftmax(dropout=0.0).to(device)
                        model.load_state_dict(state)
                        loaded.append(model)
                    test = collect_ensemble(loaded, test_loader, device)
                    val = collect_ensemble(loaded, val_loader, device)
                    hazard = hazard_misses(lambda loader, dev: collect_ensemble(loaded, loader, dev), args.data_dir, device)
                    latency = latency_ensemble(loaded, test_loader, device)
                    row = evaluate_scored(test, val, test_ds, oracle_ds, hazard, latency, "H(P)/ln 4")
                    row["latency_protocol"] = f"M={args.ensemble_size} 串联前向合计"
                    row["member_seeds"] = [seed + 100 * m for m in range(args.ensemble_size)]
                    row["member_val_f1"] = val_f1s
                    val_f1 = float(np.mean(val_f1s))
                    release(*loaded)
                row["val_f1"] = val_f1
                row["temperature"] = temperature
                results.setdefault(name, {})[str(seed)] = row
                print(
                    f"[seed {seed}] done {name} F1={row['test_f1']:.3f} S3R={row['s3_recall']:.3f} "
                    f"cov={row['conformal']['coverage']:.3f} missed={row['hazard']['missed']}/{row['hazard']['n']} "
                    f"ece={row['ece']:.3f} latency={row['latency_ms']:.2f} ms",
                    flush=True,
                )
                dump()
                torch.cuda.empty_cache()
    except Exception:
        dump()
        traceback.print_exc()
        raise
    print(render(results, tmc_note), flush=True)
    print(f"[完成] {args.out}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
