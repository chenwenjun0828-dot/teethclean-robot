"""Split conformal prediction for the four contact states.

The threshold is fit on the validation day only. A test window's prediction
set keeps every class whose probability is at least 1 - q_hat.
"""
import numpy as np


def nonconformity(probs: np.ndarray, labels: np.ndarray) -> np.ndarray:
    """1 - P(y). probs is (N, C)."""
    labels = np.asarray(labels, dtype=np.int64)
    return 1.0 - probs[np.arange(len(labels)), labels]


def fit_threshold(probs: np.ndarray, labels: np.ndarray, alpha: float = 0.05) -> float:
    """Finite-sample quantile: the rank ceil((n+1)(1-alpha)) order statistic."""
    scores = np.sort(nonconformity(probs, labels))
    n = len(scores)
    if n == 0:
        return 1.0
    rank = int(np.ceil((n + 1) * (1.0 - alpha)))
    rank = min(max(rank, 1), n)
    return float(scores[rank - 1])


def prediction_sets(probs: np.ndarray, q_hat: float) -> np.ndarray:
    """Boolean (N, C). Class k is included when P(k) >= 1 - q_hat."""
    return probs >= (1.0 - q_hat)


def summarize(probs: np.ndarray, labels: np.ndarray, q_hat: float, s3: int = 3) -> dict:
    labels = np.asarray(labels, dtype=np.int64)
    sets = prediction_sets(probs, q_hat)
    covered = sets[np.arange(len(labels)), labels]
    s3_true = labels == s3
    s3_in = sets[:, s3]
    return {
        "q_hat": float(q_hat),
        "coverage": float(covered.mean()) if len(labels) else float("nan"),
        "set_size": float(sets.sum(axis=1).mean()) if len(labels) else float("nan"),
        "s3_risk_recall": float(s3_in[s3_true].mean()) if s3_true.any() else float("nan"),
        "s3_false_alarm": float(s3_in[~s3_true].mean()) if (~s3_true).any() else float("nan"),
    }
