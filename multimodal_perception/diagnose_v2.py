"""Step 1 diagnosis on mock v2: is any single modality sufficient, and does the
estimated reliability carry information the oracle-free model lacks?

Train day1+2 -> select on day3 -> test on day4 (harshest drift day).
"""
import argparse
import gc
import json
import traceback
from pathlib import Path
from typing import Dict, Sequence

import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader

from async_session_dataset import AsyncSessionDataset, build_mel_filterbank
from fusion_model import RELIABILITY_FLOOR, FusionConfig, GeometryEventReliabilityFusion
from train_eval_benchmark import set_seed

ROOT = Path("data/multimodal_sessions_v2")
N_V, N_F, N_A = 12, 20, 20
MOD_SLICES = {"v": slice(0, N_V), "f": slice(N_V, N_V + N_F), "a": slice(N_V + N_F, N_V + N_F + N_A)}
MOD_NAMES = {"v": "vision", "f": "force", "a": "audio"}

ABLATIONS: Dict[str, dict] = {
    "Full (rho_est)": {},
    "Oracle rho": {"reliability": "oracle"},
    "No reliability gate": {"cfg": {"use_reliability_gate": False}},
    "No vision": {"drop": ("v",)},
    "No force": {"drop": ("f",)},
    "No audio": {"drop": ("a",)},
    "Only vision": {"drop": ("f", "a"), "cfg": {"geom_mode": "none"}},
    "Only force": {"drop": ("v", "a"), "cfg": {"geom_mode": "none"}},
    "Only audio": {"drop": ("v", "f"), "cfg": {"geom_mode": "none"}},
    "Force + geometry": {"drop": ("v", "a")},
    "Audio + geometry": {"drop": ("v", "f")},
    "No geometry": {"cfg": {"geom_mode": "none"}},
    "Geometry concat": {"cfg": {"geom_mode": "concat"}},
}


def drop_modalities(inputs: Sequence[torch.Tensor], drop: Sequence[str]):
    inputs = list(inputs)
    mask = inputs[7].clone()
    for m in drop:
        mask[:, MOD_SLICES[m]] = False
    inputs[7] = mask
    if "v" in drop:
        inputs[0] = torch.zeros_like(inputs[0])
    if "f" in drop:
        inputs[1] = torch.zeros_like(inputs[1])
    if "a" in drop:
        inputs[2] = torch.zeros_like(inputs[2])
    return inputs


@torch.no_grad()
def predict(model, loader: torch.utils.data.DataLoader, device: torch.device, drop: Sequence[str] = ()):
    model.eval()
    ys, preds, confs, rels, masks = [], [], [], [], []
    for batch in loader:
        *inputs, y = [x.to(device) for x in batch]
        rels.append(inputs[6].cpu().numpy())
        masks.append(inputs[7].cpu().numpy())
        out = model(*drop_modalities(inputs, drop))
        conf, pred = out["probs"].max(dim=-1)
        ys.append(y.cpu()); preds.append(pred.cpu()); confs.append(conf.cpu())
    return (torch.cat(ys).numpy(), torch.cat(preds).numpy(), torch.cat(confs).numpy(),
            np.concatenate(rels), np.concatenate(masks))


def confusion(y, pred):
    cm = np.zeros((4, 4), dtype=np.int64)
    for t, p in zip(y, pred):
        cm[t, p] += 1
    return cm


def f1_per_class(cm):
    out = []
    for i in range(4):
        tp = cm[i, i]; fp = cm[:, i].sum() - tp; fn = cm[i, :].sum() - tp
        p = tp / (tp + fp) if tp + fp else 0.0; r = tp / (tp + fn) if tp + fn else 0.0
        out.append(0.0 if p + r == 0 else 2 * p * r / (p + r))
    return [float(x) for x in out]


def ece(conf, correct, n_bins=15):
    ids = np.clip(np.floor(conf * n_bins).astype(np.int64), 0, n_bins - 1)
    return float(sum((ids == b).mean() * abs(correct[ids == b].mean() - conf[ids == b].mean())
                     for b in range(n_bins) if (ids == b).any()))


def class_recall(cm):
    out = []
    for i in range(4):
        tp = cm[i, i]
        fn = cm[i, :].sum() - tp
        out.append(float(tp / (tp + fn)) if tp + fn else float("nan"))
    return out


def slice_scores(y, pred, mask):
    n = int(np.sum(mask))
    if n < 8:
        return {"n": n, "f1": float("nan"), "s3_recall": float("nan")}
    cm = confusion(y[mask], pred[mask])
    return {"n": n, "f1": float(np.mean(f1_per_class(cm))), "s3_recall": class_recall(cm)[3]}


def window_quality(ds):
    quality = {m: np.empty(len(ds), dtype=np.float64) for m in MOD_SLICES}
    for i in range(len(ds)):
        rel, mask = ds[i][6].numpy(), ds[i][7].numpy()
        for m, sl in MOD_SLICES.items():
            keep = mask[sl]
            quality[m][i] = float(np.mean(rel[sl][keep])) if keep.any() else float("nan")
    return quality


def train_one(spec: dict, train_loader, val_loader, device, epochs: int, log_prefix: str = ""):
    cfg = FusionConfig(**spec.get("cfg", {}))
    drop = spec.get("drop", ())
    model = GeometryEventReliabilityFusion(cfg).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)
    best_f1, best_state = -1.0, None
    for epoch in range(epochs):
        model.train()
        for batch in train_loader:
            *inputs, y = [x.to(device) for x in batch]
            opt.zero_grad()
            loss = F.cross_entropy(model(*drop_modalities(inputs, drop))["logits"], y, label_smoothing=0.05)
            loss.backward()
            opt.step()
        f1 = float(np.mean(f1_per_class(confusion(*predict(model, val_loader, device, drop)[:2]))))
        if log_prefix:
            print(f"{log_prefix} epoch {epoch + 1}/{epochs} val F1={f1:.3f}", flush=True)
        if f1 > best_f1:
            best_f1, best_state = f1, {k: v.cpu().clone() for k, v in model.state_dict().items()}
    model.load_state_dict(best_state)
    return model, best_f1


def session_predictions(model, sess_dir: Path, device, drop=(), reliability="estimate"):
    ds = AsyncSessionDataset.__new__(AsyncSessionDataset)
    ds.window_s, ds.max_age_s, ds.reliability = 0.40, 0.45, reliability
    ds.mel_fb = build_mel_filterbank()
    ds.sessions = [ds._load_session(sess_dir)]
    sess = ds.sessions[0]
    valid = np.where(sess["t_lbl"] >= sess["t0"] + 0.40)[0]
    ds.index_map = [(0, int(k)) for k in valid]
    pred = predict(model, DataLoader(ds, batch_size=64), device, drop)[1]
    return sess["t_lbl"][valid] - sess["t0"], pred


def hazard_timing(model, device, drop=(), reliability="estimate"):
    """First S3 alarm inside each day4 hazard segment, plus alarms raised during the lead-in ramp."""
    delays, missed, early = [], 0, []
    for sess_dir in sorted((ROOT / "day4").glob("session_*")):
        hazards = json.loads((sess_dir / "meta.json").read_text(encoding="utf-8"))["hazards"]
        t_rel, pred = session_predictions(model, sess_dir, device, drop, reliability)
        for h in hazards:
            onset, end = float(h["onset"]), float(h["end"])
            alarm = (t_rel >= onset) & (t_rel <= end) & (pred == 3)
            early.append(bool(((t_rel >= h["ramp_start"]) & (t_rel < onset) & (pred == 3)).any()))
            if alarm.any():
                delays.append(float(t_rel[alarm][0] - onset))
            else:
                missed += 1
    return {"n": len(delays) + missed, "missed": missed,
            "delay_p50_ms": 1000 * float(np.median(delays)) if delays else float("nan"),
            "delay_p90_ms": 1000 * float(np.percentile(delays, 90)) if delays else float("nan"),
            "early_warning_frac": float(np.mean(early))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=12)
    ap.add_argument("--seeds", type=int, nargs="+", default=[42])
    ap.add_argument("--out", type=str, default="outputs/diagnose_v2")
    args = ap.parse_args()

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    device_info = {"type": device.type, "name": torch.cuda.get_device_name(0) if device.type == "cuda" else "cpu"}
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"device={device_info['type']} name={device_info['name']} gate_floor={RELIABILITY_FLOOR}", flush=True)

    cache = {}

    def dataset(day_names, reliability):
        key = (tuple(day_names), reliability)
        if key not in cache:
            cache[key] = AsyncSessionDataset([ROOT / d for d in day_names], stride_steps=2, reliability=reliability)
        return cache[key]

    def make(day_names, reliability, shuffle):
        return DataLoader(dataset(day_names, reliability), batch_size=32, shuffle=shuffle)

    # Reliability estimate vs ground truth: independent of the model, computed once per split.
    rho_report = {}
    for split in ["day1_2", "day3", "day4"]:
        names = ["day1", "day2"] if split == "day1_2" else [split]
        est = AsyncSessionDataset([ROOT / d for d in names], stride_steps=2, reliability="estimate")
        orc = AsyncSessionDataset([ROOT / d for d in names], stride_steps=2, reliability="oracle")
        est_rel = np.stack([est[i][6].numpy() for i in range(len(est))])
        orc_rel = np.stack([orc[i][6].numpy() for i in range(len(orc))])
        mask = np.stack([est[i][7].numpy() for i in range(len(est))])
        per_mod = {}
        for m, sl in MOD_SLICES.items():
            e, o, k = est_rel[:, sl], orc_rel[:, sl], mask[:, sl]
            ok = k & (e == e) & (o == o)
            e, o = e[ok], o[ok]
            border = (e >= 0.35) & (e < RELIABILITY_FLOOR)
            per_mod[m] = {
                "r": float(np.corrcoef(e, o)[0, 1]),
                "est_when_clean": float(e[o > 0.9].mean()) if (o > 0.9).any() else float("nan"),
                "est_when_degraded": float(e[o < 0.35].mean()) if (o < 0.35).any() else float("nan"),
                "frac_border": float(border.mean()) if len(e) else float("nan"),
                "n_degraded": int((o < 0.35).sum()),
            }
        rho_report[split] = per_mod
        print(f"[rho] {split}: " + " | ".join(
            f"{MOD_NAMES[m]} r={v['r']:.3f} clean->{v['est_when_clean']:.2f} degraded->{v['est_when_degraded']:.2f} border={v['frac_border']:.2f}"
            for m, v in per_mod.items()), flush=True)

    q_test = window_quality(dataset(["day4"], "oracle"))
    fail = {m: q_test[m] < 0.35 for m in q_test}
    clean = np.min(np.stack([q_test[m] for m in q_test]), axis=0) > 0.9
    print(
        f"test windows: {len(clean)} | clean {int(clean.sum())} | "
        + " | ".join(f"q_{m}<0.35 {int(fail[m].sum())}" for m in fail),
        flush=True,
    )

    def dump(results):
        payload = {
            "device": device_info,
            "gate_floor": RELIABILITY_FLOOR,
            "gate": "min(0, log(rho/floor)); rho at or above the floor is not penalized",
            "rho": rho_report,
            "results": results,
            "epochs": args.epochs,
            "seeds": args.seeds,
        }
        (out_dir / "results.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
        (out_dir / "table.md").write_text(render_table(results), encoding="utf-8")

    results = {}
    for seed in args.seeds:
        for name, spec in ABLATIONS.items():
            print(f"[seed {seed}] start {name}", flush=True)
            try:
                set_seed(seed)
                rel = spec.get("reliability", "estimate")
                drop = spec.get("drop", ())
                model, val_f1 = train_one(spec, make(["day1", "day2"], rel, True), make(["day3"], rel, False), device, args.epochs)
                y, pred, conf, _, _ = predict(model, make(["day4"], rel, False), device, drop)
                cm = confusion(y, pred)
                res = {
                    "val_f1": val_f1,
                    "test_f1": float(np.mean(f1_per_class(cm))),
                    "test_acc": float((y == pred).mean()),
                    "test_ece": ece(conf, y == pred),
                    "f1_per_class": f1_per_class(cm),
                    "s3_recall": class_recall(cm)[3],
                    "f1_clean": float(np.mean(f1_per_class(confusion(y[clean], pred[clean])))),
                    "fail": {m: slice_scores(y, pred, fail[m]) for m in fail},
                    "hazard": hazard_timing(model, device, drop, rel),
                }
                results.setdefault(name, {})[str(seed)] = res
                fail_txt = " ".join(f"q{m.upper()} {res['fail'][m]['f1']:.3f}/{res['fail'][m]['s3_recall']:.2f}" for m in fail)
                print(f"[seed {seed}] {name:20s} val F1={val_f1:.3f} | test F1={res['test_f1']:.3f} acc={res['test_acc']:.3f} ECE={res['test_ece']:.3f} "
                      f"S3 F1={res['f1_per_class'][3]:.3f} S3 R={res['s3_recall']:.3f} | clean {res['f1_clean']:.3f} {fail_txt} "
                      f"| delay p50={res['hazard']['delay_p50_ms']:.0f} ms missed={res['hazard']['missed']}/{res['hazard']['n']}", flush=True)
                del model
                gc.collect()
                if device.type == "cuda":
                    torch.cuda.empty_cache()
                dump(results)
            except Exception:
                dump(results)
                traceback.print_exc()
                raise

    table = render_table(results)
    print("\n" + table)
    print(f"\n[完成] 结果保存至 {out_dir} device={device_info['type']} name={device_info['name']}")


def render_table(results):
    def fmt(values):
        values = np.asarray(values, dtype=float)
        values = values[np.isfinite(values)]
        if len(values) == 0:
            return "—"
        text = f"{values.mean():.3f}"
        if len(values) > 1:
            text += f"±{values.std():.3f}"
        return text

    head = ["| 配置 | Val F1 | Test F1 | Acc | ECE | S3 F1 | S3 召回 | 清洁窗 F1 | qV<0.35 F1 | qV S3召回 | qF<0.35 F1 | qF S3召回 | qA<0.35 F1 | qA S3召回 | S3 延迟 p50 (ms) | 漏报 |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    lines = list(head)
    for name, per_seed in results.items():
        rows = list(per_seed.values())
        def col(key):
            return fmt([r[key] for r in rows])
        def fail(mod, key):
            return fmt([r["fail"][mod][key] for r in rows])
        delay = fmt([r["hazard"]["delay_p50_ms"] for r in rows])
        miss = sum(r["hazard"]["missed"] for r in rows)
        n = sum(r["hazard"]["n"] for r in rows)
        lines.append(
            f"| {name} | {col('val_f1')} | {col('test_f1')} | {col('test_acc')} | {col('test_ece')} | "
            f"{fmt([r['f1_per_class'][3] for r in rows])} | {col('s3_recall')} | {col('f1_clean')} | "
            f"{fail('v','f1')} | {fail('v','s3_recall')} | {fail('f','f1')} | {fail('f','s3_recall')} | "
            f"{fail('a','f1')} | {fail('a','s3_recall')} | {delay} | {miss}/{n} |"
        )
    return "\n".join(lines)


if __name__ == "__main__":
    main()
