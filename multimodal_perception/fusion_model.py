import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import torch
import torch.nn as nn
import torch.nn.functional as F


@dataclass
class FusionConfig:
    d_model: int = 128
    num_classes: int = 4          # S0, S1, S2, S3
    geom_dim: int = 6             # [d_g, d_s, theta, kappa, v_t, r_g]
    force_dim: int = 10           # 6D F/T + normal/tangential/derivatives
    audio_mels: int = 96          # Log-Mel 频带数
    dropout: float = 0.1

    # --- E5 消融实验开关 ---
    geom_mode: str = "query"      # "query" | "concat" | "none"
    use_time_bias: bool = True    # b_time(t - tau)
    use_event_bias: bool = True   # lambda_e * c(tau)
    use_reliability_gate: bool = True  # log(rho + eps)
    reliability_beta: float = 1.0      # 1 即原公式；>1 只放大负惩罚，不改变 floor


RELIABILITY_FLOOR = 0.45


def reliability_penalty(reliabilities: torch.Tensor, beta: float = 1.0) -> torch.Tensor:
    """beta * min(0, log(rho / floor))。rho 不低于 floor 时惩罚为 0。beta=1 为原公式。"""
    rel = reliabilities.clamp(min=0.0, max=1.0)
    penalty = torch.clamp(torch.log(rel + 1e-6) - math.log(RELIABILITY_FLOOR), max=0.0)
    return penalty if beta == 1.0 else beta * penalty


class ResidualBlock2D(nn.Module):
    def __init__(self, in_ch: int, out_ch: int, stride: int = 1):
        super().__init__()
        self.conv1 = nn.Conv2d(in_ch, out_ch, 3, stride=stride, padding=1, bias=False)
        self.bn1 = nn.BatchNorm2d(out_ch)
        self.conv2 = nn.Conv2d(out_ch, out_ch, 3, stride=1, padding=1, bias=False)
        self.bn2 = nn.BatchNorm2d(out_ch)
        self.shortcut = (
            nn.Sequential(nn.Conv2d(in_ch, out_ch, 1, stride=stride, bias=False), nn.BatchNorm2d(out_ch))
            if stride != 1 or in_ch != out_ch
            else nn.Identity()
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        out = F.relu(self.bn1(self.conv1(x)), inplace=True)
        out = self.bn2(self.conv2(out))
        return F.relu(out + self.shortcut(x), inplace=True)


class VisualEncoder(nn.Module):
    """轻量化 ResNet 风格 ROI 编码器: (B, N_v, 3, H, W) -> (B, N_v, d_model)"""
    def __init__(self, d_model: int = 128):
        super().__init__()
        self.stem = nn.Sequential(
            nn.Conv2d(3, 32, kernel_size=5, stride=2, padding=2, bias=False),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(3, stride=2, padding=1),
        )
        self.layer1 = ResidualBlock2D(32, 64, stride=2)
        self.layer2 = ResidualBlock2D(64, 128, stride=2)
        self.layer3 = ResidualBlock2D(128, d_model, stride=2)
        self.pool = nn.AdaptiveAvgPool2d(1)

    def forward(self, imgs: torch.Tensor) -> torch.Tensor:
        b, n_v, c, h, w = imgs.shape
        x = imgs.view(b * n_v, c, h, w)
        x = self.stem(x)
        x = self.layer1(x)
        x = self.layer2(x)
        x = self.layer3(x)
        x = self.pool(x).flatten(1)
        return x.view(b, n_v, -1)


class CausalConv1dBlock(nn.Module):
    """因果卷积块：严格只看当前及过去时刻，防止未来信息泄漏"""
    def __init__(self, in_ch: int, out_ch: int, kernel_size: int = 3, dilation: int = 1, stride: int = 1):
        super().__init__()
        self.pad = (kernel_size - 1) * dilation
        self.conv = nn.Conv1d(in_ch, out_ch, kernel_size, stride=stride, dilation=dilation)
        self.norm = nn.BatchNorm1d(out_ch)
        self.res = nn.Conv1d(in_ch, out_ch, 1, stride=stride) if (in_ch != out_ch or stride != 1) else nn.Identity()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        out = F.pad(x, (self.pad, 0))
        out = F.relu(self.norm(self.conv(out)), inplace=True)
        return out + self.res(x)


class ForceTCNEncoder(nn.Module):
    """力觉因果 TCN: (B, T_f, 10) -> (B, N_f, d_model)，80点下采样至20个Token（每20ms一个）"""
    def __init__(self, in_dim: int = 10, d_model: int = 128):
        super().__init__()
        self.net = nn.Sequential(
            CausalConv1dBlock(in_dim, 64, kernel_size=3, dilation=1, stride=2),
            CausalConv1dBlock(64, 128, kernel_size=3, dilation=2, stride=2),
            CausalConv1dBlock(128, d_model, kernel_size=3, dilation=4, stride=1),
        )

    def forward(self, force_seq: torch.Tensor) -> torch.Tensor:
        x = force_seq.transpose(1, 2)  # (B, 10, T_f)
        out = self.net(x)              # (B, d_model, N_f)
        return out.transpose(1, 2)     # (B, N_f, d_model)


class AudioLogMelEncoder(nn.Module):
    """声觉 Log-Mel CNN: (B, T_a, 96) -> (B, N_a, d_model)"""
    def __init__(self, n_mels: int = 96, d_model: int = 128):
        super().__init__()
        self.conv = nn.Sequential(
            nn.Conv2d(1, 32, kernel_size=3, stride=(2, 1), padding=1, bias=False),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
            nn.Conv2d(32, 64, kernel_size=3, stride=(2, 2), padding=1, bias=False),
            nn.BatchNorm2d(64),
            nn.ReLU(inplace=True),
            nn.Conv2d(64, d_model, kernel_size=3, stride=(2, 1), padding=1, bias=False),
            nn.BatchNorm2d(d_model),
            nn.ReLU(inplace=True),
        )

    def forward(self, log_mel: torch.Tensor) -> torch.Tensor:
        # log_mel: (B, T_a, 96) -> (B, 1, 96, T_a)
        x = log_mel.transpose(1, 2).unsqueeze(1)
        feat = self.conv(x)           # (B, d_model, F', N_a)
        feat = feat.mean(dim=2)       # 沿频率维平均池化 -> (B, d_model, N_a)
        return feat.transpose(1, 2)   # (B, N_a, d_model)


class GeometryEventReliabilityFusion(nn.Module):
    """
    核心模型：几何先验与接触事件约束的可靠性自适应多模态时序融合
    Geometry- and Contact-Event-Conditioned Reliability-Aware Multimodal Fusion
    """
    def __init__(self, cfg: FusionConfig):
        super().__init__()
        self.cfg = cfg
        d = cfg.d_model

        self.vis_enc = VisualEncoder(d)
        self.force_enc = ForceTCNEncoder(cfg.force_dim, d)
        self.audio_enc = AudioLogMelEncoder(cfg.audio_mels, d)

        # 模态类型嵌入（区分 V / F / A）
        self.mod_embed = nn.Embedding(3, d)

        # 几何先验编码器
        self.geom_mlp = nn.Sequential(
            nn.Linear(cfg.geom_dim, d),
            nn.LayerNorm(d),
            nn.ReLU(inplace=True),
            nn.Linear(d, d),
        )
        # 当 geom_mode != "query" 时使用的可学习默认 Query
        self.default_query = nn.Parameter(torch.randn(1, d) * 0.02)

        # Cross-Attention 投影
        self.q_proj = nn.Linear(d, d)
        self.k_proj = nn.Linear(d, d)
        self.v_proj = nn.Linear(d, d)

        # 时间差偏置 b_time(t - tau_{m,j})
        self.time_bias_mlp = nn.Sequential(
            nn.Linear(1, 16),
            nn.ReLU(inplace=True),
            nn.Linear(16, 1),
        )
        # 可学习接触事件权重 lambda_e
        self.lambda_e = nn.Parameter(torch.tensor(1.0))

        # 分类头与置信度输出
        clf_in = d * 2 if cfg.geom_mode == "concat" else d
        self.classifier = nn.Sequential(
            nn.LayerNorm(clf_in),
            nn.Linear(clf_in, d),
            nn.ReLU(inplace=True),
            nn.Dropout(cfg.dropout),
            nn.Linear(d, cfg.num_classes),
        )

    def forward(
        self,
        vis_imgs: torch.Tensor,          # (B, N_v, 3, H, W)
        force_seq: torch.Tensor,         # (B, T_f, 10)
        audio_mel: torch.Tensor,         # (B, T_a, 96)
        geom_prior: torch.Tensor,        # (B, 6)
        token_ages: torch.Tensor,        # (B, N_total)  观测年龄 (t - tau_{m,j}) >= 0，单位秒
        event_scores: torch.Tensor,      # (B, N_total)  接触事件强度 c(tau_{m,j}) in [0, 1]
        reliabilities: torch.Tensor,     # (B, N_total)  模态可靠性 rho_{m,j} in [0, 1]
        valid_mask: torch.Tensor,        # (B, N_total)  bool，True 表示有效，False 表示缺失/过期/未来
    ) -> Dict[str, torch.Tensor]:
        b = vis_imgs.size(0)
        device = vis_imgs.device

        # 1. 各模态独立编码
        t_v = self.vis_enc(vis_imgs)     # (B, N_v, d)
        t_f = self.force_enc(force_seq)  # (B, N_f, d)
        t_a = self.audio_enc(audio_mel)  # (B, N_a, d)

        n_v, n_f, n_a = t_v.size(1), t_f.size(1), t_a.size(1)

        # 加上模态类型嵌入
        t_v = t_v + self.mod_embed(torch.zeros(1, n_v, dtype=torch.long, device=device))
        t_f = t_f + self.mod_embed(torch.ones(1, n_f, dtype=torch.long, device=device))
        t_a = t_a + self.mod_embed(torch.full((1, n_a), 2, dtype=torch.long, device=device))

        tokens = torch.cat([t_v, t_f, t_a], dim=1)  # (B, N_total, d)

        # 2. 构造融合 Query
        g_emb = self.geom_mlp(geom_prior)  # (B, d)
        if self.cfg.geom_mode == "query":
            q_raw = g_emb
        else:
            q_raw = self.default_query.expand(b, -1)

        q = self.q_proj(q_raw).unsqueeze(1)  # (B, 1, d)
        k = self.k_proj(tokens)              # (B, N, d)
        v = self.v_proj(tokens)              # (B, N, d)

        # 3. 核心跨模态注意力分数计算
        scores = torch.bmm(q, k.transpose(1, 2)).squeeze(1) / math.sqrt(self.cfg.d_model)  # (B, N)

        if self.cfg.use_time_bias:
            b_time = self.time_bias_mlp(token_ages.unsqueeze(-1)).squeeze(-1)
            scores = scores + b_time

        if self.cfg.use_event_bias:
            scores = scores + self.lambda_e * event_scores

        if self.cfg.use_reliability_gate:
            # 只惩罚明显失效的 token。直接 log(rho) 会把 rho≈0.4–0.7 的临界窗口一并压掉，
            # 这些窗口仍带类别信息，无门控模型用得上，门控反而更差。
            scores = scores + reliability_penalty(reliabilities, beta=self.cfg.reliability_beta)

        # Mask 掉缺失/过期/未来数据
        scores = scores.masked_fill(~valid_mask, -1e9)
        attn_weights = F.softmax(scores, dim=-1)  # (B, N)

        # 4. 加权聚合与分类输出
        z_t = torch.bmm(attn_weights.unsqueeze(1), v).squeeze(1)  # (B, d)
        if self.cfg.geom_mode == "concat":
            z_out = torch.cat([z_t, g_emb], dim=-1)
        else:
            z_out = z_t

        logits = self.classifier(z_out)
        probs = F.softmax(logits, dim=-1)
        confidence, pred = probs.max(dim=-1)

        # 统计各模态获得的注意力权重总和（便于论文可解释性画图）
        w_vis = attn_weights[:, :n_v].sum(dim=-1)
        w_force = attn_weights[:, n_v : n_v + n_f].sum(dim=-1)
        w_audio = attn_weights[:, n_v + n_f :].sum(dim=-1)

        return {
            "logits": logits,
            "probs": probs,
            "pred": pred,
            "confidence": confidence,
            "attn_weights": attn_weights,
            "modality_weights": torch.stack([w_vis, w_force, w_audio], dim=-1),  # (B, 3)
        }
