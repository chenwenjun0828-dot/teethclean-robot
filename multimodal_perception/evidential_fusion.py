"""Dirichlet evidential fusion with Shafer discounting and Dempster-Shafer combination.

Sensory views and geometry each emit non-negative evidence. Geometry is its own
view, never the attention query. Only vision, force and audio are discounted by
a window-level reliability. The fused opinion is a Dirichlet whose mean is the
class probability and whose mass u is the uncertainty passed to the controller.
"""
import math

import torch
import torch.nn as nn
import torch.nn.functional as F

from fusion_model import AudioLogMelEncoder, ForceTCNEncoder, VisualEncoder, reliability_penalty

N_CLASSES = 4
N_V, N_F, N_A = 12, 20, 20
MOD_SLICES = {"v": slice(0, N_V), "f": slice(N_V, N_V + N_F), "a": slice(N_V + N_F, N_V + N_F + N_A)}


def shafer_discount(belief: torch.Tensor, uncertainty: torch.Tensor, rho: torch.Tensor):
    """b' = rho * b, u' = 1 - rho * (1 - u). rho is per window, in [0, 1]."""
    rho = rho.view(-1, 1).clamp(0.0, 1.0)
    u = uncertainty.view(-1, 1).clamp(0.0, 1.0)
    belief = belief.clamp(min=0.0)
    discounted = rho * belief
    u_out = 1.0 - rho * (1.0 - u)
    return discounted, u_out


def dempster_combine(b1: torch.Tensor, u1: torch.Tensor, b2: torch.Tensor, u2: torch.Tensor, eps: float = 1e-6):
    """Combine two singleton-plus-uncertainty opinions. Returns b, u, K."""
    u1 = u1.view(-1, 1)
    u2 = u2.view(-1, 1)
    conflict = b1.sum(-1, keepdim=True) * b2.sum(-1, keepdim=True) - (b1 * b2).sum(-1, keepdim=True)
    conflict = conflict.clamp(0.0, 1.0 - eps)
    norm = (1.0 - conflict).clamp(min=eps)
    belief = (b1 * b2 + b1 * u2 + b2 * u1) / norm
    uncertainty = (u1 * u2) / norm
    total = (belief.sum(-1, keepdim=True) + uncertainty).clamp(min=eps)
    return belief / total, uncertainty / total, conflict.squeeze(-1)


def opinion_to_dirichlet(belief: torch.Tensor, uncertainty: torch.Tensor, n_classes: int = N_CLASSES):
    """alpha = b * (C / u) + 1, so the Dirichlet mean is b + u/C."""
    u = uncertainty.view(-1, 1).clamp(min=1e-6, max=1.0)
    strength = n_classes / u
    alpha = belief.clamp(min=0.0) * strength + 1.0
    probs = alpha / alpha.sum(-1, keepdim=True).clamp(min=eps_sum())
    return alpha, probs


def eps_sum():
    return 1e-6


# Cephes coefficients. torch.digamma / torch.lgamma JIT through NVRTC, and this
# machine's NVRTC is CUDA 12.0 while the PyTorch kernels ask for the 12.1 builtins.
_DIGAMMA_COEFFS = (
    8.33333333333333333333e-2,
    -2.10927960927960927961e-2,
    7.57575757575757575758e-3,
    -4.16666666666666666667e-3,
    3.96825396825396825397e-3,
    -8.33333333333333333333e-3,
    8.33333333333333333333e-2,
)
_LGAMMA_COEFFS = (
    0.99999999999980993,
    676.5203681218851,
    -1259.1392167224028,
    771.32342877765313,
    -176.61502916214059,
    12.507343278686905,
    -0.13857109526572012,
    9.9843695780195716e-6,
    1.5056327351493116e-7,
)


def digamma(x: torch.Tensor) -> torch.Tensor:
    """psi(x) for x > 0, by the recurrence onto the x >= 10 asymptotic series."""
    result = torch.zeros_like(x)
    for _ in range(9):
        small = x < 10.0
        result = result - torch.where(small, 1.0 / x, torch.zeros_like(x))
        x = torch.where(small, x + 1.0, x)
    z = 1.0 / (x * x)
    series = torch.zeros_like(x)
    for coeff in _DIGAMMA_COEFFS:
        series = series * z + coeff
    return result + torch.log(x) - 0.5 / x - z * series


def lgamma(x: torch.Tensor) -> torch.Tensor:
    """log Gamma(x) for x > 0, Lanczos approximation with g = 7."""
    z = x - 1.0
    acc = torch.full_like(x, _LGAMMA_COEFFS[0])
    for i, coeff in enumerate(_LGAMMA_COEFFS[1:], start=1):
        acc = acc + coeff / (z + i)
    t = z + 7.5
    log_2pi = x.new_tensor(math.log(2.0 * math.pi))
    return 0.5 * log_2pi + (z + 0.5) * torch.log(t) - t + torch.log(acc)


def dirichlet_kl(alpha: torch.Tensor) -> torch.Tensor:
    """KL(Dir(alpha) || Dir(1..1)), one scalar per batch row."""
    ones = torch.ones_like(alpha)
    sum_alpha = alpha.sum(-1, keepdim=True)
    kl = (
        lgamma(sum_alpha)
        - lgamma(alpha).sum(-1, keepdim=True)
        - lgamma(ones.new_full(sum_alpha.shape, float(alpha.shape[-1])))
        + ((alpha - ones) * (digamma(alpha) - digamma(sum_alpha))).sum(-1, keepdim=True)
    )
    return kl.squeeze(-1)


def tmc_loss(
    alpha: torch.Tensor,
    target: torch.Tensor,
    epoch: int,
    anneal_epochs: int = 10,
    kl_scale: float = 1.0,
) -> torch.Tensor:
    """Digamma expected cross-entropy plus annealed KL on non-target evidence.

    kl_scale caps the annealing coefficient. 1.0 is the original TMC ceiling;
    the hybrid model uses 0.2 so the KL term does not flatten the fused evidence.
    """
    y = F.one_hot(target, alpha.shape[-1]).to(alpha.dtype)
    strength = alpha.sum(-1, keepdim=True)
    ace = (y * (digamma(strength) - digamma(alpha))).sum(-1)
    tilde = y + (1.0 - y) * alpha
    anneal = kl_scale * min(1.0, float(epoch) / float(anneal_epochs))
    return (ace + anneal * dirichlet_kl(tilde)).mean()


def scale_dirichlet(alpha: torch.Tensor, temperature: torch.Tensor):
    """Shrink or stretch evidence: alpha' = 1 + (alpha - 1) / T. Argmax is unchanged."""
    temperature = temperature.to(dtype=alpha.dtype, device=alpha.device).clamp(min=1e-3)
    evidence = (alpha - 1.0).clamp(min=0.0) / temperature
    scaled = evidence + 1.0
    denom = scaled.sum(-1, keepdim=True).clamp(min=1e-6)
    probs = scaled / denom
    uncertainty = alpha.new_full(alpha.shape[:1], float(alpha.shape[-1])) / denom.squeeze(-1)
    return scaled, probs, uncertainty


def fuse_opinions(opinions):
    """Sequentially combine (belief, uncertainty) pairs. opinions is non-empty."""
    belief, uncertainty = opinions[0]
    conflicts = []
    kept = belief.new_ones(belief.shape[0])
    for other_b, other_u in opinions[1:]:
        belief, uncertainty, conflict = dempster_combine(belief, uncertainty, other_b, other_u)
        conflicts.append(conflict)
        kept = kept * (1.0 - conflict)
    conflict_total = 1.0 - kept
    stacked = torch.stack(conflicts, dim=-1) if conflicts else conflict_total.unsqueeze(-1)
    return belief, uncertainty, conflict_total, stacked


class _EvidenceHead(nn.Module):
    def __init__(self, d_model: int, n_classes: int):
        super().__init__()
        self.net = nn.Sequential(
            nn.LayerNorm(d_model),
            nn.Linear(d_model, d_model),
            nn.ReLU(inplace=True),
            nn.Linear(d_model, n_classes),
        )

    def forward(self, z: torch.Tensor) -> torch.Tensor:
        return F.softplus(self.net(z))


def _masked_mean(tokens: torch.Tensor, valid: torch.Tensor) -> torch.Tensor:
    weight = valid.to(tokens.dtype).unsqueeze(-1)
    return (tokens * weight).sum(1) / weight.sum(1).clamp(min=1.0)


def _window_rho(reliability: torch.Tensor, valid: torch.Tensor) -> torch.Tensor:
    weight = valid.to(reliability.dtype)
    return (reliability * weight).sum(1) / weight.sum(1).clamp(min=1.0)


class EvidentialFusion(nn.Module):
    """Sensory evidence heads, plus either an independent geometry head or a joint one.

    fusion="independent" keeps the original four-view model. fusion="hybrid_evidential"
    replaces the geometry head with one cross-modal head: a learned query attends
    over the sensory tokens, and the 128-d aggregate is concatenated with the
    geometry embedding. That 256-d vector emits Dirichlet evidence and is combined
    with the three discounted sensory opinions. Geometry is never the query.
    """

    def __init__(
        self,
        d_model: int = 128,
        n_classes: int = N_CLASSES,
        use_reliability: bool = True,
        fusion: str = "independent",
        kl_scale: float = 1.0,
    ):
        super().__init__()
        if fusion not in ("independent", "hybrid_evidential"):
            raise ValueError(f"unknown fusion mode {fusion}")
        self.n_classes = n_classes
        self.d_model = d_model
        self.use_reliability = use_reliability
        self.fusion = fusion
        self.kl_scale = kl_scale
        self.register_buffer("evidence_temperature", torch.tensor(1.0))
        self.vis_enc = VisualEncoder(d_model)
        self.force_enc = ForceTCNEncoder(10, d_model)
        self.audio_enc = AudioLogMelEncoder(96, d_model)
        self.geom_mlp = nn.Sequential(
            nn.Linear(6, d_model),
            nn.LayerNorm(d_model),
            nn.ReLU(inplace=True),
            nn.Linear(d_model, d_model),
        )
        view_names = ("v", "f", "a", "g") if fusion == "independent" else ("v", "f", "a")
        self.heads = nn.ModuleDict({name: _EvidenceHead(d_model, n_classes) for name in view_names})
        if fusion == "hybrid_evidential":
            self.mod_embed = nn.Embedding(3, d_model)
            self.default_query = nn.Parameter(torch.randn(1, d_model) * 0.02)
            self.q_proj = nn.Linear(d_model, d_model)
            self.k_proj = nn.Linear(d_model, d_model)
            self.v_proj = nn.Linear(d_model, d_model)
            self.time_bias_mlp = nn.Sequential(nn.Linear(1, 16), nn.ReLU(inplace=True), nn.Linear(16, 1))
            self.lambda_e = nn.Parameter(torch.tensor(1.0))
            self.joint_head = _EvidenceHead(d_model * 2, n_classes)

    def _joint_feature(self, tokens, geom_prior, token_ages, event_scores, reliabilities, valid_mask):
        device = geom_prior.device
        typed = []
        for index, name in enumerate(("v", "f", "a")):
            count = tokens[name].shape[1]
            typed.append(tokens[name] + self.mod_embed(torch.full((1, count), index, dtype=torch.long, device=device)))
        sequence = torch.cat(typed, dim=1)
        geometry = self.geom_mlp(geom_prior)
        query = self.q_proj(self.default_query.expand(geom_prior.shape[0], -1)).unsqueeze(1)
        key = self.k_proj(sequence)
        value = self.v_proj(sequence)
        scores = torch.bmm(query, key.transpose(1, 2)).squeeze(1) / math.sqrt(self.d_model)
        scores = scores + self.time_bias_mlp(token_ages.unsqueeze(-1)).squeeze(-1)
        scores = scores + self.lambda_e * event_scores
        if self.use_reliability:
            scores = scores + reliability_penalty(reliabilities)
        scores = scores.masked_fill(~valid_mask, -1e9)
        weights = F.softmax(scores, dim=-1)
        pooled = torch.bmm(weights.unsqueeze(1), value).squeeze(1)
        return torch.cat([pooled, geometry], dim=-1)

    def forward(self, vis_imgs, force_seq, audio_mel, geom_prior, token_ages, event_scores, reliabilities, valid_mask):
        tokens = {
            "v": self.vis_enc(vis_imgs),
            "f": self.force_enc(force_seq),
            "a": self.audio_enc(audio_mel),
        }
        evidence = {}
        rhos = {}
        for name, sl in MOD_SLICES.items():
            pooled = _masked_mean(tokens[name], valid_mask[:, sl])
            evidence[name] = self.heads[name](pooled)
            rho = _window_rho(reliabilities[:, sl], valid_mask[:, sl])
            rhos[name] = rho if self.use_reliability else torch.ones_like(rho)
        order = ["v", "f", "a"]
        joint_feature = None
        if self.fusion == "independent":
            del token_ages, event_scores
            evidence["g"] = self.heads["g"](self.geom_mlp(geom_prior))
            rhos["g"] = torch.ones(vis_imgs.shape[0], device=vis_imgs.device, dtype=evidence["g"].dtype)
            order.append("g")
        else:
            joint_feature = self._joint_feature(tokens, geom_prior, token_ages, event_scores, reliabilities, valid_mask)
            evidence["j"] = self.joint_head(joint_feature)
            rhos["j"] = torch.ones(vis_imgs.shape[0], device=vis_imgs.device, dtype=evidence["j"].dtype)
            order.append("j")

        opinions = []
        alphas = {}
        for name in order:
            alpha = evidence[name] + 1.0
            strength = alpha.sum(-1, keepdim=True)
            belief = evidence[name] / strength
            uncertainty = self.n_classes / strength
            belief, uncertainty = shafer_discount(belief, uncertainty, rhos[name])
            opinions.append((belief, uncertainty))
            alphas[name] = alpha

        belief, uncertainty, conflict_total, conflict_steps = fuse_opinions(opinions)
        alpha_fused, probs = opinion_to_dirichlet(belief, uncertainty, self.n_classes)
        if float(self.evidence_temperature) != 1.0:
            alpha_fused, probs, uncertainty = scale_dirichlet(alpha_fused, self.evidence_temperature)
            uncertainty = uncertainty.view(-1, 1)
        confidence, pred = probs.max(dim=-1)
        out = {
            "evidence": evidence,
            "alpha_views": alphas,
            "alpha": alpha_fused,
            "probs": probs,
            "pred": pred,
            "confidence": confidence,
            "u": uncertainty.view(-1),
            "belief": belief,
            "conflict": conflict_total,
            "conflict_steps": conflict_steps,
            "rho": rhos,
        }
        if joint_feature is not None:
            out["joint_feature"] = joint_feature
        return out

    def loss(self, outputs, target, epoch: int, anneal_epochs: int = 10) -> torch.Tensor:
        fused = tmc_loss(outputs["alpha"], target, epoch, anneal_epochs, self.kl_scale)
        views = [
            tmc_loss(alpha, target, epoch, anneal_epochs, self.kl_scale)
            for alpha in outputs["alpha_views"].values()
        ]
        return fused + torch.stack(views).mean()
