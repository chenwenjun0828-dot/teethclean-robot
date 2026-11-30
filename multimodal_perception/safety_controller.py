from dataclasses import dataclass
from typing import Dict, Optional
import numpy as np


@dataclass
class SafetyControllerConfig:
    # 标称速度与边界 (mm/s)
    v_nom: float = 4.0
    v_min: float = 0.5

    # 第一层：物理硬约束阈值（不依赖神经网络，独立兜底）
    f_soft_warn: float = 2.0      # 软预警/卸力参考线 (N)
    f_hard_stop: float = 2.4      # 过力硬停止阈值 (N)
    d_gingiva_hard_mm: float = 0.45  # 牙龈极近硬红线 (mm)
    d_gingiva_warn_mm: float = 0.80  # 牙龈预警边界 (mm)
    d_safe_ref_mm: float = 1.20      # 安全裕度归一化参考 (mm)
    rho_hard_fail: float = 0.05      # 极端观测失效阈值

    # 第二层：感知驱动自适应参数
    conf_low_thresh: float = 0.65    # 低置信度阈值
    rho_low_thresh: float = 0.35     # 低可靠性阈值
    k_s0: float = 0.65               # S0 非接触：谨慎接近速度倍率
    k_s1: float = 1.00               # S1 正常接触：标称推进倍率
    k_s2: float = 0.55               # S2 沉积接触：减速以增强局部清洁
    dwell_s2: float = 1.80           # S2 局部停留/重复清洁倍率
    k_s3_soft: float = 0.15          # S3 预测倾向：大幅降速准备撤离
    k_uncertain: float = 0.50        # 低置信度或低可靠性时的保守降速倍率
    retreat_speed: float = -1.5      # 触发保护/S3 确认时的回退速度 (mm/s，负值表示沿法向/轨迹撤离)


class TwoLayerSafetyController:
    """
    两层安全控制器：
    - Layer 1 (Hard Guard): 物理硬阈值保护（力上限、牙龈极近红线、严重失效）
    - Layer 2 (Adaptive Policy): 融合状态概率 P(S_t)、置信度、可靠性 rho_t 与安全裕度 d_safe 计算 v_cmd
    """

    def __init__(self, cfg: Optional[SafetyControllerConfig] = None):
        self.cfg = cfg or SafetyControllerConfig()
        self.latched_stop = False

    def reset(self):
        self.latched_stop = False

    def _phi_geometry(self, d_gingiva_mm: float) -> float:
        """几何安全裕度因子 phi(d_safe) in [0.1, 1.0]"""
        cfg = self.cfg
        d_safe = d_gingiva_mm - cfg.d_gingiva_hard_mm
        span = max(cfg.d_safe_ref_mm - cfg.d_gingiva_hard_mm, 1e-3)
        return float(np.clip(d_safe / span, 0.15, 1.0))

    def _psi_perception(self, probs: np.ndarray, confidence: float, rho_t: float) -> float:
        """
        状态概率 P(S_t)、置信度与观测可靠性 rho_t 映射因子 psi(P(S_t), rho_t)
        probs 顺序: [P(S0), P(S1), P(S2), P(S3)]
        """
        cfg = self.cfg
        p0, p1, p2, p3 = [float(x) for x in probs]

        # 期望状态倍率（加权 S0~S3 行为倾向）
        expected_factor = (
            p0 * cfg.k_s0
            + p1 * cfg.k_s1
            + p2 * cfg.k_s2
            + p3 * cfg.k_s3_soft
        )

        # 若 S3 概率较高，额外施加风险惩罚
        if p3 > 0.45:
            expected_factor = min(expected_factor, cfg.k_s3_soft * (1.0 - 0.5 * p3))

        # 置信度或观测可靠性偏低时，向保守倍率收缩
        quality_scale = 1.0
        if confidence < cfg.conf_low_thresh or rho_t < cfg.rho_low_thresh:
            quality_scale = cfg.k_uncertain

        return float(np.clip(expected_factor * quality_scale, 0.0, 1.2))

    def step_baseline_a(self, f_norm_or_fz: float, d_gingiva_mm: float) -> Dict[str, float]:
        """A 组：固定速度 + 仅硬阈值保护"""
        cfg = self.cfg
        hard_triggered = (abs(f_norm_or_fz) >= cfg.f_hard_stop) or (d_gingiva_mm <= cfg.d_gingiva_hard_mm)
        if hard_triggered:
            self.latched_stop = True
        if self.latched_stop:
            return {"v_cmd": cfg.retreat_speed, "dwell_factor": 1.0, "hard_guard": 1.0, "mode_code": 3.0}
        return {"v_cmd": cfg.v_nom, "dwell_factor": 1.0, "hard_guard": 0.0, "mode_code": 1.0}

    def step_adaptive_c(
        self,
        probs: np.ndarray,
        confidence: float,
        rho_t: float,
        f_norm_or_fz: float,
        d_gingiva_mm: float,
    ) -> Dict[str, float]:
        """C 组：第一层硬阈值 + 第二层感知驱动自适应速度与停留调节"""
        cfg = self.cfg
        pred_state = int(np.argmax(probs))

        # 1. 第一层：独立硬保护
        hard_triggered = (
            abs(f_norm_or_fz) >= cfg.f_hard_stop
            or d_gingiva_mm <= cfg.d_gingiva_hard_mm
            or (rho_t < cfg.rho_hard_fail and abs(f_norm_or_fz) >= cfg.f_soft_warn)
        )
        if hard_triggered:
            self.latched_stop = True

        if self.latched_stop:
            return {
                "v_cmd": cfg.retreat_speed,
                "dwell_factor": 1.0,
                "hard_guard": 1.0,
                "pred_state": float(pred_state),
                "mode_code": 3.0,
            }

        # 2. 第二层：几何裕度 + 感知概率/可靠性自适应调速
        phi = self._phi_geometry(d_gingiva_mm)
        psi = self._psi_perception(probs, confidence, rho_t)
        v_raw = cfg.v_nom * phi * psi

        # 检测到 S3 或逼近牙龈预警区时，提前大幅降速甚至进入撤离/保护缓冲
        if pred_state == 3 and confidence >= cfg.conf_low_thresh:
            v_cmd = min(v_raw, cfg.v_min * 0.4)
            dwell = 1.0
            mode_code = 2.5
        elif d_gingiva_mm <= cfg.d_gingiva_warn_mm or abs(f_norm_or_fz) >= cfg.f_soft_warn:
            v_cmd = min(v_raw, cfg.v_min)
            dwell = 1.2
            mode_code = 2.0
        elif pred_state == 2 and confidence >= cfg.conf_low_thresh:
            v_cmd = float(np.clip(v_raw, cfg.v_min, cfg.v_nom))
            dwell = cfg.dwell_s2
            mode_code = 1.5
        else:
            v_cmd = float(np.clip(v_raw, cfg.v_min, cfg.v_nom))
            dwell = 1.0
            mode_code = 1.0

        return {
            "v_cmd": float(v_cmd),
            "dwell_factor": float(dwell),
            "hard_guard": 0.0,
            "pred_state": float(pred_state),
            "mode_code": float(mode_code),
        }
