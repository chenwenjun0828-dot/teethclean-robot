import unittest

import numpy as np

from safety_controller_v2 import CtrlV2Config, d_margin, session_metrics, simulate, v_stop


class MarginTest(unittest.TestCase):
    def test_uncertainty_expands_the_margin_and_cuts_speed(self):
        cfg = CtrlV2Config()
        low = d_margin(0.0, cfg, True)
        high = d_margin(1.0, cfg, True)
        fixed = d_margin(1.0, cfg, False)
        self.assertAlmostEqual(fixed, cfg.d_hard_mm)
        self.assertGreater(high, low)
        self.assertAlmostEqual(v_stop(cfg.d_hard_mm, high, cfg), 0.0)
        self.assertGreater(v_stop(2.0, low, cfg), v_stop(2.0, high, cfg))


class PlantTest(unittest.TestCase):
    def test_nominal_speed_tracks_the_reference(self):
        cfg = CtrlV2Config(tau_force_s=0.02)
        t = np.linspace(0.0, 1.0, 51)
        d_ref = 2.0 - 0.4 * t
        f_ref = np.full_like(t, 1.0)
        pred = np.ones(len(t), dtype=int)
        u = np.zeros(len(t))
        risk = np.zeros(len(t), dtype=bool)
        sim = simulate("A", d_ref, f_ref, pred, u, risk, 0.02, cfg)
        self.assertLess(float(np.max(np.abs(sim["d"] - d_ref))), 1e-6)
        self.assertLess(float(np.max(np.abs(sim["f"] - f_ref))), 0.05)

    def test_stop_holds_a_standoff_while_the_reference_closes(self):
        cfg = CtrlV2Config()
        d_ref = np.array([2.0, 1.5, 1.0, 0.4])
        f_ref = np.zeros(4)
        pred = np.array([1, 1, 1, 1])
        # Force group C to see S1 and a margin that already stops at 1.6 mm.
        cfg.d_hard_mm = 1.6
        sim = simulate("C", d_ref, f_ref, pred, np.zeros(4), np.zeros(4, dtype=bool), 0.02, cfg)
        self.assertGreater(float(sim["d"].min()), 1.5)

    def test_force_scale_limits_the_tracked_force(self):
        cfg = CtrlV2Config(tau_force_s=0.02, f_soft=1.2, f_hard=1.5)
        n = 40
        d_ref = np.full(n, 2.0)
        f_ref = np.full(n, 2.4)
        pred = np.ones(n, dtype=int)
        sim_a = simulate("A", d_ref, f_ref, pred, np.zeros(n), np.zeros(n, dtype=bool), 0.02, cfg)
        sim_b = simulate("B", d_ref, f_ref, pred, np.zeros(n), np.zeros(n, dtype=bool), 0.02, cfg)
        self.assertGreater(float(sim_a["f"][-1]), float(sim_b["f"][-1]))
        self.assertLess(float(sim_b["f"][-1]), cfg.f_soft)

    def test_high_uncertainty_stops_farther_out_than_the_fixed_margin(self):
        cfg = CtrlV2Config()
        d_ref = np.linspace(2.2, 0.2, 80)
        f_ref = np.full(80, 0.9)
        pred = np.ones(80, dtype=int)
        low = np.zeros(80)
        high = np.ones(80)
        risk = np.zeros(80, dtype=bool)
        sim_c = simulate("C", d_ref, f_ref, pred, low, risk, 0.02, cfg)
        sim_d = simulate("D", d_ref, f_ref, pred, high, risk, 0.02, cfg)
        self.assertGreater(float(sim_d["d"].min()), float(sim_c["d"].min()))
        self.assertGreater(float(sim_d["margin"].max()), cfg.d_hard_mm)
        stats = session_metrics(sim_d, np.arange(80) * 0.02, [], 0.02, cfg)
        self.assertGreater(stats["min_dg_mm"], cfg.d_hard_mm)


if __name__ == "__main__":
    unittest.main()
