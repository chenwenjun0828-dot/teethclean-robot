"""Numerical checks for discounting, Dempster combination, the loss, and one train step."""
import unittest

import torch

from conformal import fit_threshold, prediction_sets, summarize
from evidential_fusion import (
    EvidentialFusion,
    dempster_combine,
    dirichlet_kl,
    scale_dirichlet,
    shafer_discount,
    tmc_loss,
)


class DiscountAndDempsterTest(unittest.TestCase):
    def test_discount_endpoints(self):
        belief = torch.tensor([[0.6, 0.1, 0.0, 0.0]])
        uncertainty = torch.tensor([0.3])
        same_b, same_u = shafer_discount(belief, uncertainty, torch.tensor([1.0]))
        self.assertTrue(torch.allclose(same_b, belief))
        self.assertTrue(torch.allclose(same_u, uncertainty.view(1, 1)))
        zero_b, zero_u = shafer_discount(belief, uncertainty, torch.tensor([0.0]))
        self.assertTrue(torch.allclose(zero_b, torch.zeros_like(belief)))
        self.assertTrue(torch.allclose(zero_u, torch.ones_like(same_u)))

    def test_discount_keeps_unit_mass(self):
        belief = torch.tensor([[0.4, 0.2, 0.1, 0.0], [0.0, 0.0, 0.0, 0.5]])
        uncertainty = torch.tensor([0.3, 0.5])
        rho = torch.tensor([0.2, 0.8])
        out_b, out_u = shafer_discount(belief, uncertainty, rho)
        mass = out_b.sum(-1) + out_u.view(-1)
        self.assertTrue(torch.allclose(mass, torch.ones(2), atol=1e-6))

    def test_known_dempster_pair(self):
        b1 = torch.tensor([[0.5, 0.0, 0.0, 0.0]])
        b2 = torch.tensor([[0.0, 0.5, 0.0, 0.0]])
        u = torch.tensor([0.5])
        belief, uncertainty, conflict = dempster_combine(b1, u, b2, u)
        self.assertAlmostEqual(float(conflict), 0.25, places=5)
        self.assertTrue(torch.allclose(belief, torch.tensor([[1 / 3, 1 / 3, 0.0, 0.0]]), atol=1e-5))
        self.assertAlmostEqual(float(uncertainty), 1 / 3, places=5)
        self.assertAlmostEqual(float(belief.sum() + uncertainty), 1.0, places=5)

    def test_kl_is_zero_on_the_uniform_dirichlet(self):
        alpha = torch.ones(3, 4)
        self.assertTrue(torch.allclose(dirichlet_kl(alpha), torch.zeros(3), atol=1e-5))

    def test_annealing_starts_at_zero(self):
        alpha = torch.tensor([[1.0, 8.0, 1.0, 1.0], [3.0, 1.0, 1.0, 1.0]])
        target = torch.tensor([0, 0])
        cold = tmc_loss(alpha, target, epoch=0, anneal_epochs=10)
        warm = tmc_loss(alpha, target, epoch=10, anneal_epochs=10)
        self.assertTrue(torch.isfinite(cold) and torch.isfinite(warm))
        self.assertGreater(float(warm), float(cold))


class ForwardBackwardTest(unittest.TestCase):
    def test_one_step_is_finite(self):
        torch.manual_seed(0)
        model = EvidentialFusion(use_reliability=True)
        batch = 2
        vis = torch.rand(batch, 12, 3, 64, 64)
        force = torch.randn(batch, 80, 10)
        audio = torch.rand(batch, 40, 96)
        geom = torch.randn(batch, 6)
        ages = torch.rand(batch, 52)
        events = torch.rand(batch, 52)
        rho = torch.rand(batch, 52)
        valid = torch.ones(batch, 52, dtype=torch.bool)
        target = torch.tensor([0, 3])
        out = model(vis, force, audio, geom, ages, events, rho, valid)
        self.assertEqual(tuple(out["probs"].shape), (batch, 4))
        self.assertTrue(torch.allclose(out["probs"].sum(-1), torch.ones(batch), atol=1e-4))
        self.assertTrue(torch.all(out["u"] > 0) and torch.all(out["u"] <= 1))
        self.assertTrue(torch.all(out["conflict"] >= 0) and torch.all(out["conflict"] < 1))
        for name in ("v", "f", "a", "g"):
            self.assertTrue(torch.all(out["evidence"][name] >= 0))
        loss = model.loss(out, target, epoch=1)
        loss.backward()
        grad = model.vis_enc.stem[0].weight.grad
        self.assertIsNotNone(grad)
        self.assertTrue(torch.isfinite(grad).all())
        self.assertGreater(float(grad.abs().sum()), 0.0)
        self.assertTrue(torch.isfinite(model.heads["g"].net[-1].weight.grad).all())

    def test_disabled_reliability_ignores_rho(self):
        torch.manual_seed(0)
        model = EvidentialFusion(use_reliability=False)
        model.eval()
        vis = torch.rand(1, 12, 3, 64, 64)
        force = torch.randn(1, 80, 10)
        audio = torch.rand(1, 40, 96)
        geom = torch.randn(1, 6)
        ages = torch.rand(1, 52)
        events = torch.rand(1, 52)
        valid = torch.ones(1, 52, dtype=torch.bool)
        low = torch.zeros(1, 52)
        high = torch.ones(1, 52)
        with torch.no_grad():
            a = model(vis, force, audio, geom, ages, events, low, valid)["probs"]
            b = model(vis, force, audio, geom, ages, events, high, valid)["probs"]
        self.assertTrue(torch.allclose(a, b, atol=1e-5))


class HybridTest(unittest.TestCase):
    def _batch(self):
        torch.manual_seed(0)
        vis = torch.rand(2, 12, 3, 64, 64)
        force = torch.randn(2, 80, 10)
        audio = torch.rand(2, 40, 96)
        geom = torch.randn(2, 6)
        ages = torch.rand(2, 52)
        events = torch.rand(2, 52)
        rho = torch.rand(2, 52)
        valid = torch.ones(2, 52, dtype=torch.bool)
        return vis, force, audio, geom, ages, events, rho, valid

    def test_joint_feature_is_256_and_geometry_is_not_the_query(self):
        model = EvidentialFusion(fusion="hybrid_evidential", kl_scale=0.2)
        self.assertTrue(hasattr(model, "default_query"))
        self.assertNotIn("g", model.heads)
        out = model(*self._batch())
        self.assertEqual(tuple(out["joint_feature"].shape), (2, 256))
        self.assertTrue(torch.allclose(out["probs"].sum(-1), torch.ones(2), atol=1e-4))
        self.assertIn("j", out["alpha_views"])
        loss = model.loss(out, torch.tensor([1, 3]), epoch=4)
        loss.backward()
        self.assertTrue(torch.isfinite(model.q_proj.weight.grad).all())
        self.assertGreater(float(model.q_proj.weight.grad.abs().sum()), 0.0)
        self.assertTrue(torch.isfinite(model.joint_head.net[-1].weight.grad).all())

    def test_disabled_reliability_ignores_rho(self):
        torch.manual_seed(0)
        model = EvidentialFusion(fusion="hybrid_evidential", use_reliability=False)
        model.eval()
        vis, force, audio, geom, ages, events, _, valid = self._batch()
        with torch.no_grad():
            low = model(vis, force, audio, geom, ages, events, torch.zeros(2, 52), valid)["probs"]
            high = model(vis, force, audio, geom, ages, events, torch.ones(2, 52), valid)["probs"]
        self.assertTrue(torch.allclose(low, high, atol=1e-5))

    def test_temperature_keeps_the_argmax_and_raises_uncertainty(self):
        alpha = torch.tensor([[8.0, 2.0, 1.2, 1.2]])
        _, probs, uncertainty = scale_dirichlet(alpha, torch.tensor(2.0))
        self.assertEqual(int(probs.argmax()), 0)
        self.assertGreater(float(uncertainty), 4.0 / 12.4)

    def test_kl_scale_lowers_the_ceiling(self):
        alpha = torch.tensor([[1.0, 8.0, 1.0, 1.0]])
        target = torch.tensor([0])
        full = tmc_loss(alpha, target, epoch=10, kl_scale=1.0)
        capped = tmc_loss(alpha, target, epoch=10, kl_scale=0.2)
        self.assertGreater(float(full), float(capped))


class ConformalTest(unittest.TestCase):
    def test_perfect_scores_keep_the_true_class(self):
        probs = torch.eye(4).numpy()
        labels = [0, 1, 2, 3]
        q = fit_threshold(probs, labels, alpha=0.05)
        self.assertLessEqual(q, 0.0 + 1e-8)
        report = summarize(probs, labels, q)
        self.assertEqual(report["coverage"], 1.0)
        self.assertEqual(report["s3_risk_recall"], 1.0)
        self.assertEqual(report["s3_false_alarm"], 0.0)
        self.assertTrue(prediction_sets(probs, q)[3, 3])


if __name__ == "__main__":
    unittest.main()
