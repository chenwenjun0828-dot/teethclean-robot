"""Signal-quality based modality reliability, no labels and no oracle.

Each estimator maps a physical symptom of degradation to rho in [0, 1]:
- vision: contrast collapse and brightening under water fog;
- force: white-noise floor from a 4th-order difference (contact steps touch
  only four samples, tonal ripple is attenuated, the median ignores both);
- audio: spectral flatness in 2-16 kHz, gated by band energy so a quiet
  noise floor stays reliable and only a loud broadband splash falls.
Thresholds are physical constants; on real data they should be set from a
known-clean idle segment.
"""
from dataclasses import dataclass
import numpy as np


@dataclass
class QualityThresholds:
    v_std_lo: float = 0.040
    v_std_hi: float = 0.110
    v_bright_hi: float = 0.70
    v_bright_lo: float = 0.85
    # Ramps are wider than one 400 ms window can estimate. A 0.03 N force
    # ramp made every partial fault fall to 0 or 1.
    f_sigma_hi: float = 0.075   # noise std (N) at or below this -> rho = 1
    f_sigma_lo: float = 0.200   # noise std (N) at or above this -> rho = 0
    a_flat_lo: float = 0.20
    a_flat_hi: float = 0.70
    # Median 2–16 kHz power. session_20261212_162207 idle and dry contact
    # sit near 2e-12, so they stay reliable. Broadband noise around a few
    # percent of full scale (rms about 0.05) crosses a_energy_hi and is then
    # rejected for being flat. A loud but peaky scaler tone stays high.
    a_energy_lo: float = 1.0e-7
    a_energy_hi: float = 1.0e-5


TH = QualityThresholds()
_D4_NOISE_GAIN = np.sqrt(70.0)  # std of 4th difference of unit white noise


def _ramp(x, lo, hi):
    return np.clip((x - lo) / (hi - lo), 0.0, 1.0)


def vision_quality(frames01: np.ndarray) -> np.ndarray:
    """frames01 (k, 3, H, W) in [0, 1] -> (k,) quality per frame."""
    gray = frames01.mean(axis=1).reshape(len(frames01), -1)
    std = gray.std(axis=1)
    mean = gray.mean(axis=1)
    return _ramp(std, TH.v_std_lo, TH.v_std_hi) * _ramp(TH.v_bright_lo - mean, 0.0, TH.v_bright_lo - TH.v_bright_hi)


def force_noise_sigma(fz: np.ndarray) -> float:
    """White-noise std (N) of a normal-force window at 200 Hz."""
    x = np.asarray(fz, dtype=np.float64)
    if len(x) < 16:
        return float("nan")
    d4 = np.diff(x, n=4)
    return float(np.median(np.abs(d4)) * 1.4826 / _D4_NOISE_GAIN)


def force_quality(fz: np.ndarray) -> float:
    sigma = force_noise_sigma(fz)
    return 0.0 if not np.isfinite(sigma) else float(_ramp(TH.f_sigma_lo - sigma, 0.0, TH.f_sigma_lo - TH.f_sigma_hi))


def mel_center_hz(n_mels: int = 96, fmin: float = 100.0, fmax: float = 18000.0) -> np.ndarray:
    hz_to_mel = lambda hz: 2595.0 * np.log10(1.0 + hz / 700.0)
    mel_to_hz = lambda m: 700.0 * (10.0 ** (m / 2595.0) - 1.0)
    mels = np.linspace(hz_to_mel(fmin), hz_to_mel(fmax), n_mels + 2)[1:-1]
    return mel_to_hz(mels)


def _band_power(log_mel: np.ndarray) -> np.ndarray:
    power = np.expm1(np.clip(np.asarray(log_mel, dtype=np.float64), 0.0, 30.0)) / 1e4
    return power[:, mel_center_hz(power.shape[1]) >= 2000.0]


def audio_flatness(log_mel: np.ndarray) -> float:
    """Median over frames of the geometric/arithmetic mean ratio of 2-16 kHz power."""
    band = _band_power(log_mel)
    scale = np.median(band, axis=1, keepdims=True)
    band = band + np.maximum(1e-6 * scale, 1e-18)
    flatness = np.exp(np.log(band).mean(axis=1)) / band.mean(axis=1)
    return float(np.median(flatness))


def audio_quality(log_mel: np.ndarray) -> float:
    """Quiet or tonal audio stays high. A loud broadband splash falls off."""
    energy = float(np.median(_band_power(log_mel)))
    quiet = 1.0 - _ramp(energy, TH.a_energy_lo, TH.a_energy_hi)
    tonal = _ramp(TH.a_flat_hi - audio_flatness(log_mel), 0.0, TH.a_flat_hi - TH.a_flat_lo)
    return float(quiet + (1.0 - quiet) * tonal)
