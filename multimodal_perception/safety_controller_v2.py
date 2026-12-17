"""Kinematic safety controller for the hybrid evidential policy.

The recorded session is the scenario: perception stays on that causal clock.
Executed gingiva distance and contact force integrate the command. Full nominal
speed reproduces the recording. Slowing scales only the closing part of the
reference, so a stop leaves a standoff instead of entering the forbidden zone.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class CtrlV2Config:
    v_nom: float = 4.0
    v_s2: float = 2.2
    retreat: float = -1.5
    d_hard_mm: float = 0.45
    kappa_mm: float = 0.70
    tau_s: float = 0.25
    f_soft: float = 1.60
    f_hard: float = 2.00
    sigmoid_k: float = 8.0
    risk_hold_steps: int = 3
    tau_force_s: float = 0.05
    d_cap_mm: float = 3.0


def sigma_g(u_tilde: float, k: float) -> float:
    x = float(np.clip(u_tilde, 0.0, 1.0))
    return float(1.0 / (1.0 + np.exp(-k * (x - 0.5))))


def d_margin(u_tilde: float, cfg: CtrlV2Config, use_uncertainty: bool) -> float:
    grow = sigma_g(u_tilde, cfg.sigmoid_k) if use_uncertainty else 0.0
    return cfg.d_hard_mm + cfg.kappa_mm * grow


def v_stop(d_g_mm: float, margin_mm: float, cfg: CtrlV2Config) -> float:
    return max(0.0, (d_g_mm - margin_mm) / cfg.tau_s)


def _force_scale(force_n: float, persistent_risk: bool, cfg: CtrlV2Config) -> float:
    if persistent_risk or force_n >= cfg.f_hard:
        return 0.0
    if force_n >= cfg.f_soft:
        span = max(cfg.f_hard - cfg.f_soft, 1e-6)
        return float(np.clip((cfg.f_hard - force_n) / span, 0.0, 1.0))
    return 1.0


def command(mode, d_g, force_n, pred, u_tilde, s3_risk, hold, cfg: CtrlV2Config):
    """One control step. mode is A, B, C or D. hold counts consecutive risk flags."""
    pred = int(pred)
    risk = bool(s3_risk)
    hold = hold + 1 if risk else 0
    persistent = hold >= cfg.risk_hold_steps
    if mode == "A":
        return {"v": cfg.v_nom, "scale": 1.0, "margin": cfg.d_hard_mm, "hold": 0}
    if mode == "B":
        scale = _force_scale(force_n, False, cfg)
        speed = cfg.retreat if force_n >= cfg.f_hard else cfg.v_nom
        return {"v": speed, "scale": scale, "margin": cfg.d_hard_mm, "hold": 0}
    use_u = mode == "D"
    margin = d_margin(u_tilde if use_u else 0.0, cfg, use_u)
    limit = v_stop(d_g, margin, cfg)
    retreat = pred == 3 or (use_u and risk)
    if retreat:
        speed = cfg.retreat
    elif pred == 2:
        speed = min(limit, cfg.v_s2)
    else:
        speed = min(limit, cfg.v_nom)
    scale = _force_scale(force_n, use_u and persistent, cfg) if use_u else 1.0
    return {"v": float(speed), "scale": float(scale), "margin": float(margin), "hold": hold}


def simulate(mode, d_ref, f_ref, pred, u_tilde, s3_risk, dt, cfg: CtrlV2Config | None = None):
    """Integrate one session. References and perception arrays share one clock."""
    cfg = cfg or CtrlV2Config()
    n = len(d_ref)
    d = np.zeros(n)
    f = np.zeros(n)
    speed = np.zeros(n)
    scale = np.ones(n)
    margin = np.full(n, cfg.d_hard_mm)
    d[0] = float(d_ref[0])
    f[0] = max(0.0, float(f_ref[0]))
    hold = 0
    for k in range(n - 1):
        cmd = command(mode, d[k], f[k], pred[k], u_tilde[k], s3_risk[k], hold, cfg)
        speed[k] = cmd["v"]
        scale[k] = cmd["scale"]
        margin[k] = cmd["margin"]
        hold = cmd["hold"]
        delta = float(d_ref[k + 1] - d_ref[k])
        if cmd["v"] >= 0.0:
            fraction = min(max(cmd["v"], 0.0) / cfg.v_nom, 1.0)
            applied = delta if delta > 0.0 else fraction * delta
            d[k + 1] = float(np.clip(d[k] + applied, 0.0, cfg.d_cap_mm))
        else:
            d[k + 1] = float(np.clip(d[k] + abs(cmd["v"]) * dt, 0.0, cfg.d_cap_mm))
        target = max(0.0, cmd["scale"] * float(f_ref[k]))
        f[k + 1] = max(0.0, f[k] + (dt / cfg.tau_force_s) * (target - f[k]))
    last = command(mode, d[-1], f[-1], pred[-1], u_tilde[-1], s3_risk[-1], hold, cfg)
    speed[-1] = last["v"]
    scale[-1] = last["scale"]
    margin[-1] = last["margin"]
    return {"d": d, "f": f, "v": speed, "scale": scale, "margin": margin}


def _events(mask: np.ndarray) -> int:
    if len(mask) == 0 or not np.any(mask):
        return 0
    prev = np.concatenate([[False], mask[:-1]])
    return int(np.sum(mask & ~prev))


def session_metrics(sim, t, hazards, dt, cfg: CtrlV2Config):
    d, f, speed, scale = sim["d"], sim["f"], sim["v"], sim["scale"]
    over = f > cfg.f_soft
    inside = d < cfg.d_hard_mm
    delays = []
    early = 0
    for h in hazards:
        acted = (t >= h["ramp_start"]) & (t <= h["end"]) & ((speed < 0.5 * cfg.v_nom) | (scale < 0.95) | (speed < 0.0))
        if acted.any():
            delays.append(float(t[acted][0] - h["onset"]))
            early += int(t[acted][0] < h["onset"])
        else:
            delays.append(np.nan)
    finite = [x for x in delays if np.isfinite(x)]
    return {
        "max_force_n": float(f.max()),
        "overforce_count": _events(over),
        "overforce_s": float(over.sum() * dt),
        "min_dg_mm": float(d.min()),
        "intrusion_count": _events(inside),
        "intrusion_s": float(inside.sum() * dt),
        "response_s": delays,
        "response_median_s": float(np.median(finite)) if finite else float("nan"),
        "early_count": early,
        "hazard_n": len(hazards),
        "completion": float(np.clip(speed, 0.0, cfg.v_nom).mean() / cfg.v_nom),
    }
