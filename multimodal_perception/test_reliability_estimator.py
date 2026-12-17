import json
import unittest
from pathlib import Path

import numpy as np

from reliability_estimator import TH, audio_quality, force_noise_sigma, force_quality, mel_center_hz, vision_quality


def _tone_mel(freqs_hz, n_frames=40, n_mels=96):
    hz = mel_center_hz(n_mels)
    log_mel = np.full((n_frames, n_mels), 1e-3)
    for f in freqs_hz:
        log_mel[:, int(np.argmin(np.abs(hz - f)))] = 10.0
    return log_mel


class ReliabilityEstimatorTest(unittest.TestCase):
    def test_force_noise_ignores_contact_step_and_ripple(self):
        rng = np.random.default_rng(0)
        t = np.arange(80) / 200.0
        clean = 0.06 * rng.standard_normal(80)
        clean[40:] += 1.0                      # contact step inside the window
        clean += 0.08 * np.sin(2 * np.pi * 35 * t)  # ripple at the S1 frequency
        faulty = 0.25 * rng.standard_normal(80)
        self.assertLess(abs(force_noise_sigma(clean) - 0.06), 0.015)
        self.assertGreater(force_noise_sigma(faulty), 0.2)
        self.assertEqual(force_quality(clean), 1.0)
        self.assertEqual(force_quality(faulty), 0.0)

    def test_vision_quality_contrast_and_fog(self):
        rng = np.random.default_rng(1)
        clear = rng.uniform(0.0, 1.0, (4, 3, 64, 64)).astype(np.float32)
        foggy = (0.2 * clear + 0.8 * 0.92).astype(np.float32)
        self.assertTrue((vision_quality(clear) > 0.95).all())
        self.assertTrue((vision_quality(foggy) < 0.05).all())

    def test_audio_quality_tonal_vs_broadband(self):
        self.assertGreater(audio_quality(_tone_mel([3200, 5200, 6400])), 0.95)
        self.assertGreater(audio_quality(np.zeros((40, 96))), 0.85)
        self.assertLess(audio_quality(np.full((40, 96), 10.0)), 0.05)

    def test_threshold_ordering(self):
        self.assertLess(TH.f_sigma_hi, TH.f_sigma_lo)
        self.assertLess(TH.v_std_lo, TH.v_std_hi)
        self.assertLess(TH.v_bright_hi, TH.v_bright_lo)
        self.assertLess(TH.a_flat_lo, TH.a_flat_hi)
        self.assertLess(TH.a_energy_lo, TH.a_energy_hi)

    def test_reliability_penalty_spares_borderline_rho(self):
        import torch
        from fusion_model import reliability_penalty

        penalty = reliability_penalty(torch.tensor([1.0, 0.60, 0.45, 0.05]))
        self.assertEqual(float(penalty[0]), 0.0)
        self.assertEqual(float(penalty[1]), 0.0)
        self.assertLess(abs(float(penalty[2])), 1e-5)
        self.assertLess(float(penalty[3]), -2.0)
        sharp = reliability_penalty(torch.tensor([0.03, 1.0]), beta=5.0)
        self.assertLess(float(sharp[0]), -13.4)
        self.assertGreater(float(sharp[0]), -13.7)
        self.assertEqual(float(sharp[1]), 0.0)

    def test_s1_s2_force_draws_overlap(self):
        from generate_mock_sessions_v2 import apply_contact_force

        rng = np.random.RandomState(0)
        segs, cursor = [], 0.0
        for i in range(40):
            segs.append([cursor, cursor + 0.5, 1 if i % 2 == 0 else 2])
            cursor += 0.5
        t = np.arange(0.0, cursor, 0.005)
        fz, fx = apply_contact_force(t, segs, np.zeros(len(t), dtype=int), np.zeros(len(t)), rng)
        levels = {1: [], 2: []}
        for start, stop, state in segs:
            inside = (t >= start) & (t < stop)
            levels[state].append(float(fx[inside].mean()))
        s1, s2 = np.array(levels[1]), np.array(levels[2])
        overlap = min(s1.max(), s2.max()) - max(s1.min(), s2.min())
        self.assertGreater(overlap, 0.12)
        self.assertLess(abs(s1.mean() - s2.mean()), 0.05)
        self.assertLess(float(np.percentile(fz[fz > 0.2], 95)), 1.45)

    def test_splash_mask_covers_the_scaler_band(self):
        from generate_mock_sessions_v2 import splash_mask

        rng = np.random.RandomState(1)
        t = np.arange(48000) / 48000.0
        tone = 0.2 * np.sin(2 * np.pi * 7800 * t) + 0.15 * np.sin(2 * np.pi * 11000 * t)
        depth = 0.8
        residual = (1.0 - depth) * tone
        mask = splash_mask(t, np.full_like(t, depth), rng)

        def band_power(x):
            spec = np.abs(np.fft.rfft(x)) ** 2
            freq = np.fft.rfftfreq(len(x), 1.0 / 48000.0)
            keep = (freq >= 2000.0) & (freq <= 16000.0)
            return float(spec[keep].sum())

        self.assertGreater(band_power(mask), 4.0 * band_power(residual))


class V2DatasetReliabilityTest(unittest.TestCase):
    ROOT = Path(__file__).resolve().parents[1] / "data" / "multimodal_sessions_v2"

    def test_v2_streams_carry_no_oracle(self):
        sess = self.ROOT / "day1" / "session_01"
        if not sess.exists():
            self.skipTest("v2 mock data not generated")
        self.assertNotIn("rho_v", np.load(sess / "vision_frames.npz").files)
        self.assertNotIn("rho_f", np.load(sess / "force_stream.npz").files)
        self.assertNotIn("rho_a", json.loads((sess / "audio_meta.json").read_text(encoding="utf-8")))
        self.assertEqual(json.loads((sess / "meta.json").read_text(encoding="utf-8"))["source"], "mock_sim_v2")

    def test_estimated_reliability_tracks_oracle(self):
        if not self.ROOT.exists():
            self.skipTest("v2 mock data not generated")
        from async_session_dataset import AsyncSessionDataset

        days = [self.ROOT / "day1", self.ROOT / "day2"]
        est = AsyncSessionDataset(days, stride_steps=10, reliability="estimate")
        orc = AsyncSessionDataset(days, stride_steps=10, reliability="oracle")
        for sl, name in [(slice(0, 12), "vision"), (slice(12, 32), "force"), (slice(32, 52), "audio")]:
            e = np.concatenate([est[i][6].numpy()[sl] for i in range(len(est))])
            o = np.concatenate([orc[i][6].numpy()[sl] for i in range(len(orc))])
            k = np.concatenate([orc[i][7].numpy()[sl] for i in range(len(orc))])
            e, o = e[k], o[k]
            self.assertGreater(np.corrcoef(e, o)[0, 1], 0.85, name)
            self.assertGreater(e[o > 0.9].mean(), 0.9, name)
            self.assertGreater(int((o < 0.35).sum()), 10, f"{name}: no degraded windows to check")
            # Windows straddling the edge of a degradation window are legitimately partial.
            self.assertLess(e[o < 0.35].mean(), 0.3, name)


if __name__ == "__main__":
    unittest.main()
