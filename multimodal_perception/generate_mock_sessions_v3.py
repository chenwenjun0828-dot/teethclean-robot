"""Mock multimodal sessions v3.

v2 left three shortcuts: geometry coordinates were a state code, contact force
did not separate light / normal / overforce, and degradation jumped between
rho 0 and 1. v3 keeps the same timeline and file layout, writes to
data/multimodal_sessions_v3, and changes only those three signals.

Geometry: arm tracking error, tooth-surface undulation, and a smoothed
accel/decel at every state switch, so d_s, v_t and d_g overlap across states.
Force: S2, S1 and overforce sit on different normal-force levels, with S1/S2
overlapping; near-gingiva does not get its own force. Deep force faults add
white noise (so rho falls) and a low-frequency disturbance (so the level is
actually unreadable).
Reliability: each modality has a plateau parked inside the estimator's ramp
and a separate deep-fault plateau. Oracle q is the calibration of that
command, not a 0/1 mask.
"""
import json
import wave
from pathlib import Path

import numpy as np

from reliability_estimator import TH
from generate_mock_sessions_v2 import (
    DURATION_S,
    SR,
    build_timeline,
    hazard_lookup,
    one_pole,
    sample_day_params,
    smoothstep,
    splash_mask,
    state_lookup,
)

# Estimator ramps measured against reliability_estimator.py:
# vision alpha 0.40 -> ~0.44, 0.78 -> 0; force gain 1.42 -> ~0.5, >=8 -> 0;
# splash depth 0.20 -> ~0.54, 0.85 -> 0.
FOG_Q = (np.array([0.0, 0.20, 0.30, 0.40, 0.50, 0.60, 0.75, 1.0]), np.array([1.0, 0.95, 0.75, 0.44, 0.21, 0.06, 0.03, 0.03]))
AUDIO_Q = (np.array([0.0, 0.12, 0.16, 0.175, 0.20, 0.28, 1.0]), np.array([1.0, 0.95, 0.72, 0.48, 0.15, 0.03, 0.03]))


def track(command, dt, tau):
    """One-pole track with the filter already settled at the first command."""
    pad = max(1, int(round(1.0 / dt)))
    extended = np.concatenate([np.full(pad, command[0]), command])
    return one_pole(extended, tau, dt)[pad:]


def lookup_quality(x, table):
    return np.interp(x, table[0], table[1]).astype(np.float32)


def trapezoid(t, start, ramp, hold, level):
    width = 2.0 * ramp + hold
    x = np.zeros(len(t), dtype=np.float64)
    rise = (t >= start) & (t < start + ramp)
    hold_m = (t >= start + ramp) & (t < start + ramp + hold)
    fall = (t >= start + ramp + hold) & (t < start + width)
    if np.any(rise):
        x[rise] = smoothstep((t[rise] - start) / ramp) * level
    x[hold_m] = level
    if np.any(fall):
        x[fall] = (1.0 - smoothstep((t[fall] - start - ramp - hold) / ramp)) * level
    return x


def place_trapezoid(rng, t, lo, hi, ramp, hold, level, occupied):
    width = 2.0 * ramp + hold
    start = None
    for _ in range(40):
        cand = float(rng.uniform(lo, max(lo + 1e-3, hi - width)))
        if all(cand + width < a or cand > b for a, b in occupied):
            start = cand
            break
    if start is None:
        start = float(rng.uniform(lo, max(lo + 1e-3, hi - width)))
    occupied.append((start, start + width))
    return trapezoid(t, start, ramp, hold, level)


def force_quality_from_sigma(sigma):
    width = TH.f_sigma_lo - TH.f_sigma_hi
    return np.clip((TH.f_sigma_lo - sigma) / width, 0.03, 1.0).astype(np.float32)


def degradation_envelopes(rng, t, day_idx, force_noise, hazards):
    """Continuous fog alpha, force-noise gain and splash depth.

    The force plateau is placed at 0.090 N, the middle of the estimator ramp,
    using that day's noise floor. Day 4 keeps a longer plateau. A separate
    deep plateau drives the noise to about 0.9 N.
    """
    lo, hi = (0.8, t[-1] - 0.2)
    scale = 0.55 + 0.45 * day_idx / 3.0
    # wrench noise is split across three axes, so fz std = sigma / sqrt(3).
    # The plateau sits in the middle of the estimator ramp.
    fz_mid = 0.5 * (TH.f_sigma_hi + TH.f_sigma_lo)
    force_mid = float(np.clip(fz_mid * np.sqrt(3.0) / force_noise, 1.3, 6.0))
    force_deep = float(np.clip(1.00 * np.sqrt(3.0) / force_noise, 10.0, 45.0))
    specs = {
        "fog": (0.50, 2.55 * scale, 0.40, 0.85 * scale, 0.78),
        "force": (0.55, 2.80 * scale, force_mid, 1.00 * scale, force_deep),
        "audio": (0.45, 2.80 * scale, 0.175, 0.90 * scale, 0.85),
    }
    out = {}
    for name, (ramp, hold, mid, deep_hold, deep) in specs.items():
        taken = []
        base = 1.0 if name == "force" else 0.0
        rise = place_trapezoid(rng, t, lo, hi, ramp, hold, 1.0, taken)
        fall = place_trapezoid(rng, t, lo, hi, ramp, deep_hold, 1.0, taken)
        # The two shapes share a time axis; where both are active, keep the deeper one.
        shape = np.maximum(rise, fall)
        level = np.where(fall >= rise, deep, mid)
        env = base + (level - base) * shape
        # An S3 window looks back 400 ms, so the hazard and that look-back stay clean.
        protected = np.zeros(len(t), dtype=bool)
        for h in hazards:
            protected |= (t >= float(h["onset"]) - 0.50) & (t <= float(h["end"]) + 0.05)
        env[protected] = base
        out[name] = env
    return out


def synthesize_geometry(t, segs, hazards, rng, day):
    """d_g, d_s, theta, kappa, v_t, r_g with tracking lag and surface ripple."""
    state = state_lookup(segs)(t)
    kind, progress = hazard_lookup(hazards)(t)
    dt = float(np.median(np.diff(t)))
    phase = rng.uniform(0, 2 * np.pi, size=4)
    # Tooth curvature and a slow arm-flex term. Neither depends on the label.
    surface = 0.62 * np.sin(2 * np.pi * t / 1.35 + phase[0]) + 0.28 * np.sin(2 * np.pi * t / 0.62 + phase[1])
    flex = 0.34 * np.sin(2 * np.pi * t / 3.4 + phase[2])
    noise = lambda s: rng.normal(0.0, s, len(t))

    hover = float(rng.uniform(0.70, 1.20))
    contact = float(rng.uniform(0.25, 0.70))
    ds_cmd = np.where(state == 0, hover, contact) + 0.90 * surface + 0.75 * flex + noise(0.12)
    ds = np.clip(track(ds_cmd, dt, 0.22), 0.0, None)

    speed = {0: rng.uniform(1.0, 2.1), 1: rng.uniform(2.7, 4.3), 2: rng.uniform(1.9, 3.5), 3: rng.uniform(2.5, 4.2)}
    vt_cmd = np.zeros(len(t))
    for start, stop, st in segs:
        m = (t >= start) & (t < stop)
        # A new draw per segment, around that state's band, so S1/S2/S3 share a wide band.
        center = speed[int(st)] if int(st) != 3 else rng.uniform(2.5, 4.2)
        vt_cmd[m] = center + rng.uniform(-0.35, 0.35)
    vt_cmd = vt_cmd + 0.40 * surface + noise(0.18)
    vt = np.clip(track(vt_cmd, dt, 0.28), 0.2, None)

    base = float(rng.uniform(1.9, 2.4))
    floor = float(rng.uniform(0.90, 1.30))
    dg_cmd = base + day["dg_bias_mm"] + 0.70 * surface + 0.30 * flex + noise(0.08)
    gingiva = (kind == 2) & (state != 3)
    dg_cmd = np.where(gingiva, dg_cmd - (base - 1.50) * progress, dg_cmd)
    in_s3 = (kind == 2) & (state == 3)
    dg_cmd = np.where(in_s3, 1.50 - (1.50 - floor) * progress + 0.55 * surface + 0.25 * flex + noise(0.08), dg_cmd)
    dg = np.clip(track(dg_cmd, dt, 0.18), 0.15, None)

    theta = np.deg2rad(18.0 + 7.0 * np.sin(0.7 * t + phase[3]) + noise(1.2))
    kappa = 0.10 + 0.07 * np.sin(0.5 * t + phase[0]) + noise(0.01)
    r_g = float(rng.uniform(0.85, 0.97))
    geom = np.stack([dg / 1000.0, ds / 1000.0, theta, kappa, vt / 1000.0, np.full(len(t), r_g)], axis=-1)
    return geom.astype(np.float32), dg, state


def synthesize_force(t, segs, hazards, rng, day, gain):
    """Normal/tangential force with overlapping S1/S2 and a distinct overforce."""
    state = state_lookup(segs)(t)
    kind, progress = hazard_lookup(hazards)(t)
    dt = float(np.median(np.diff(t)))
    fz = np.zeros(len(t))
    fx = np.zeros(len(t))
    for start, stop, st in segs:
        m = (t >= start) & (t < stop)
        if not np.any(m) or int(st) == 0:
            continue
        if int(st) == 2:
            fz_level, fx_level = rng.uniform(0.55, 1.05), rng.uniform(0.16, 0.40)
        elif int(st) == 1:
            fz_level, fx_level = rng.uniform(0.85, 1.40), rng.uniform(0.18, 0.42)
        else:
            fz_level, fx_level = rng.uniform(0.70, 1.30), rng.uniform(0.18, 0.46)
        amp = rng.uniform(0.04, 0.10)
        freq = rng.uniform(10.0, 24.0)
        fz[m] = fz_level + amp * np.sin(2 * np.pi * freq * t[m])
        fx[m] = fx_level + 0.4 * amp * np.sin(2 * np.pi * freq * t[m] + 0.6)
    over = kind == 1
    target = float(rng.uniform(1.70, 2.15))
    weight = np.where(state == 3, 0.40 + 0.60 * progress, 0.40 * progress)
    fz = np.where(over, (1.0 - weight) * fz + weight * target, fz)
    fx = np.where(over, fx + 0.12 * weight, fx)
    fz = track(fz, dt, 0.08)
    fx = track(fx, dt, 0.08)
    fz = fz + 0.06 * np.sin(2 * np.pi * 14.0 * t)

    sigma = day["force_noise_n"] * gain
    wrench = rng.normal(0.0, 1.0, size=(len(t), 6)) * (sigma[:, None] / np.sqrt(3.0))
    # Low-frequency disturbance only while the white noise has already killed rho.
    deep = gain >= 6.0
    if np.any(deep):
        wander = track(rng.normal(0.0, 1.0, len(t)), dt, 0.25)
        wrench[deep, 2] += 0.9 * wander[deep]
        wrench[deep, 0] += 0.6 * wander[deep]
    wrench[:, 0] += fx
    wrench[:, 2] += fz + day["force_bias_n"]
    return fz.astype(np.float32), wrench.astype(np.float32)


def generate_one_session(out_dir: Path, day_name: str, sess_idx: int, seed: int, day: dict, day_idx: int, duration_s: float = DURATION_S):
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.RandomState(seed)
    segs, hazards = build_timeline(rng, duration_s)
    state_at = state_lookup(segs)
    t0 = 1000.0 + sess_idx * 60.0

    t_lbl = np.arange(0.0, duration_s, 0.02)
    env_lbl = degradation_envelopes(rng, t_lbl, day_idx, day["force_noise_n"], hazards)
    q_v = lookup_quality(env_lbl["fog"], FOG_Q)
    q_f = force_quality_from_sigma(day["force_noise_n"] * env_lbl["force"] / np.sqrt(3.0))
    q_a = lookup_quality(env_lbl["audio"], AUDIO_Q)
    np.savez_compressed(out_dir / "labels.npz", timestamps_s=t0 + t_lbl, states=state_at(t_lbl))
    np.savez_compressed(out_dir / "quality_oracle.npz", timestamps_s=t0 + t_lbl, q_v=q_v, q_f=q_f, q_a=q_a)

    t_r = np.arange(0.0, duration_s, 1.0 / 125.0)
    geom, dg_mm, _ = synthesize_geometry(t_r, segs, hazards, rng, day)
    np.savez_compressed(out_dir / "robot_geom.npz", timestamps_s=t0 + t_r, geom_6d=geom)
    np.savez_compressed(out_dir / "geom_true.npz", timestamps_s=t0 + t_r, dg_true_mm=dg_mm.astype(np.float32))

    t_f = np.arange(0.0, duration_s, 1.0 / 200.0)
    gain_f = np.interp(t_f, t_lbl, env_lbl["force"])
    fz_true, wrench = synthesize_force(t_f, segs, hazards, rng, day, gain_f)
    np.savez_compressed(out_dir / "force_stream.npz", timestamps_s=t0 + t_f, wrench_6d=wrench)
    np.savez_compressed(out_dir / "force_true.npz", timestamps_s=t0 + t_f, fz_true_n=fz_true)

    t_v = np.arange(0.0, duration_s, 1.0 / 30.0)
    t_v = t_v[rng.rand(len(t_v)) > 0.03]
    _write_frames(out_dir, t0, t_v, t_lbl, env_lbl["fog"], segs, hazards, rng, day)

    _write_audio(out_dir, t0, duration_s, t_lbl, env_lbl["audio"], segs, hazards, rng, day)
    _write_meta(out_dir, day_name, t0, duration_s, segs, hazards, day, seed)
    return hazards


def _write_frames(out_dir, t0, t_v, t_lbl, fog_lbl, segs, hazards, rng, day):
    st = state_lookup(segs)(t_v)
    kind, progress = hazard_lookup(hazards)(t_v)
    fog = np.interp(t_v, t_lbl, fog_lbl)
    # Tip motion still differs by state, but the jitter and the tracking lag
    # are large enough that a single frame is not a hard state code.
    patch_x = float(rng.uniform(24.0, 40.0))
    patch_y = float(rng.uniform(28.0, 40.0))
    patch_w = float(rng.uniform(8.0, 14.0))
    patch_h = float(rng.uniform(6.0, 11.0))
    contrast = float(rng.uniform(8.0, 22.0))
    target_x = np.where(st == 0, 30.0 + 8.0 * np.sin(0.8 * t_v), patch_x + np.where(st == 2, 3.0, 1.0) * np.sin(0.6 * t_v))
    tip_x = one_pole(target_x, 0.30, 1.0 / 30.0) + rng.normal(0, day["tip_jitter_px"] + 0.8, len(t_v))
    tip_y = np.where(st == 0, 10.0, 28.0) + np.where(kind == 2, 12.0 * progress, 0.0)
    tip_y = tip_y + rng.normal(0, day["tip_jitter_px"] + 0.8, len(t_v))
    frames = np.zeros((len(t_v), 64, 64, 3), dtype=np.uint8)
    px0, px1 = int(patch_x - patch_w / 2), int(patch_x + patch_w / 2)
    py0, py1 = int(patch_y - patch_h / 2), int(patch_y + patch_h / 2)
    px0, px1 = int(np.clip(px0, 0, 63)), int(np.clip(px1, 0, 64))
    py0, py1 = int(np.clip(py0, 0, 63)), int(np.clip(py1, 0, 64))
    for i in range(len(t_v)):
        img = rng.normal(130, day["vision_noise"], size=(64, 64, 3))
        img[14:50, 12:52] = [232, 228, 210]
        img[50:, :] = [215, 130, 135]
        img[py0:py1, px0:px1] = [232 - 0.3 * contrast, 228 - 0.8 * contrast, 210 - 1.2 * contrast]
        tx = int(np.clip(round(tip_x[i]), 2, 61))
        ty = int(np.clip(round(tip_y[i]), 2, 61))
        img[max(ty - 18, 0) : ty, tx : tx + 4] = [80, 85, 95]
        img = img * day["light_gain"]
        a = float(fog[i])
        if a > 0:
            img = (1 - a) * img + a * 240.0 + rng.normal(0, 8, size=img.shape)
            blur = img.copy()
            blur[1:-1, 1:-1] = (img[1:-1, 1:-1] + img[:-2, 1:-1] + img[2:, 1:-1] + img[1:-1, :-2] + img[1:-1, 2:]) / 5.0
            img = (1 - 0.65 * a) * img + 0.65 * a * blur
        frames[i] = np.clip(img, 0, 255).astype(np.uint8)
    np.savez_compressed(out_dir / "vision_frames.npz", timestamps_s=t0 + t_v, frames_uint8=frames)


def _write_audio(out_dir, t0, duration_s, t_lbl, splash_lbl, segs, hazards, rng, day):
    n = int(duration_s * SR)
    t = np.arange(n) / SR
    st = state_lookup(segs)(t)
    kind, progress = hazard_lookup(hazards)(t)
    depth = np.interp(t, t_lbl, splash_lbl)
    audible = np.clip(1.0 - depth, 0.0, 1.0)
    env = np.stack([one_pole((st == k).astype(float), 0.03, 1.0 / SR) for k in range(4)], axis=1)
    g = day["mic_gain"]
    tone = rng.uniform(0.08, 0.18)
    band_gain = rng.uniform(0.08, 0.28)
    harsh_gain = rng.uniform(0.25, 0.9)
    audio = audible * g * (0.10 * np.sin(2 * np.pi * 3200 * t) + 0.05 * np.sin(2 * np.pi * 6400 * t))
    audio += audible * g * tone * (env[:, 1] + 0.75 * env[:, 2]) * np.sin(2 * np.pi * 5200 * t)
    shape = rng.uniform(0.3, 1.0, size=6)
    band = np.zeros(n)
    for freq, weight in zip((9300.0, 9900.0, 10600.0, 11400.0, 12100.0, 12800.0), shape):
        band += weight * np.sin(2 * np.pi * freq * t + rng.uniform(0, 2 * np.pi))
    band /= shape.sum()
    audio += audible * g * band_gain * env[:, 2] * band * (0.6 + 0.4 * np.sin(2 * np.pi * 18 * t))
    audio += audible * g * harsh_gain * 0.30 * np.where(kind == 1, progress, 0.0) * np.sin(2 * np.pi * 7800 * t)
    # Scale splash and room noise with the mic, so a quiet day does not turn a
    # partial splash into broadband noise and pin rho at 0.
    audio += day["mic_gain"] * splash_mask(t, depth, rng)
    audio += rng.normal(0, 1, n) * day["ambient_noise"] * day["mic_gain"]
    pcm = (np.clip(audio, -1.0, 1.0) * 32767.0).astype(np.int16)
    with wave.open(str(out_dir / "audio_48k.wav"), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SR)
        wf.writeframes(pcm.tobytes())
    (out_dir / "audio_meta.json").write_text(json.dumps({"t0_s": t0, "sample_rate": SR, "duration_s": duration_s}, indent=2), encoding="utf-8")


def _write_meta(out_dir, day_name, t0, duration_s, segs, hazards, day, seed):
    payload = {
        "day": day_name,
        "session": out_dir.name,
        "source": "mock_sim_v3",
        "seed": int(seed),
        "duration_s": duration_s,
        "t0_monotonic_s": t0,
        "segments": segs,
        "hazards": hazards,
        "day_params": {k: (list(v) if isinstance(v, tuple) else v) for k, v in day.items()},
        "rates_hz": {"vision": 30, "force": 200, "audio": SR, "robot_geom": 125},
    }
    (out_dir / "meta.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def main():
    root = Path("data/multimodal_sessions_v3")
    days = ["day1", "day2", "day3", "day4"]
    counts = {"overforce": 0, "near_gingiva": 0}
    for d_idx, day in enumerate(days):
        dp = sample_day_params(np.random.RandomState(800 + d_idx), d_idx, len(days))
        for s_idx in range(8):
            hz = generate_one_session(root / day / f"session_{s_idx + 1:02d}", day, s_idx, seed=12000 + 100 * d_idx + s_idx, day=dp, day_idx=d_idx)
            for h in hz:
                counts[h["kind"]] += 1
        print(f"[{day}] mic={dp['mic_gain']:.2f} force_noise={dp['force_noise_n']:.3f}", flush=True)
    print(f"[OK] 4 x 8 -> {root.resolve()} hazards={counts}", flush=True)


if __name__ == "__main__":
    main()
