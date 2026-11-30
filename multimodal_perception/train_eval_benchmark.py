import random

import numpy as np
import torch


def set_seed(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


def _macro_f1(cm: np.ndarray) -> float:
    f1s = []
    for i in range(cm.shape[0]):
        tp = float(cm[i, i])
        fp = float(cm[:, i].sum() - tp)
        fn = float(cm[i, :].sum() - tp)
        prec = tp / (tp + fp) if (tp + fp) > 0 else 0.0
        rec = tp / (tp + fn) if (tp + fn) > 0 else 0.0
        f1s.append(0.0 if (prec + rec) == 0 else 2.0 * prec * rec / (prec + rec))
    return float(np.mean(f1s))


def _ece(conf: np.ndarray, correct: np.ndarray, n_bins: int = 15) -> float:
    if len(conf) == 0:
        return 0.0
    bin_ids = np.clip(np.floor(conf * n_bins).astype(np.int64), 0, n_bins - 1)
    ece = 0.0
    n = len(conf)
    for b in range(n_bins):
        mask = bin_ids == b
        count = int(mask.sum())
        if count == 0:
            continue
        acc_b = float(correct[mask].mean())
        conf_b = float(conf[mask].mean())
        ece += (count / n) * abs(acc_b - conf_b)
    return float(ece)


@torch.no_grad()
def evaluate_model(model, loader, device, n_bins: int = 15) -> dict:
    """在给定 DataLoader 上计算准确率、宏平均 F1、ECE 和混淆矩阵。"""
    model.eval()
    num_classes = int(model.cfg.num_classes)
    ys, preds, confs = [], [], []
    for batch in loader:
        *inputs, y = [x.to(device) for x in batch]
        out = model(*inputs)
        conf, pred = out["probs"].max(dim=-1)
        ys.append(y.detach().cpu())
        preds.append(pred.detach().cpu())
        confs.append(conf.detach().cpu())

    y = torch.cat(ys).numpy()
    pred = torch.cat(preds).numpy()
    conf = torch.cat(confs).numpy()
    cm = np.zeros((num_classes, num_classes), dtype=np.int64)
    for t, p in zip(y, pred):
        cm[int(t), int(p)] += 1
    acc = float((y == pred).mean()) if len(y) else 0.0
    return {
        "macro_f1": _macro_f1(cm),
        "acc": acc,
        "ece": _ece(conf, (y == pred).astype(np.float64), n_bins=n_bins),
        "cm": cm,
    }
