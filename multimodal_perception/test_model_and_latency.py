import time
import torch
from fusion_model import FusionConfig, GeometryEventReliabilityFusion


def make_dummy_batch(batch_size: int, device: torch.device, vis_rel: float = 1.0):
    # 对应 400 ms 历史窗口配置：视觉 12 帧(96x96 ROI)，力觉 80 点(200Hz)，声觉 40 帧 Log-Mel(10ms hop)
    vis = torch.randn(batch_size, 12, 3, 96, 96, device=device)
    force = torch.randn(batch_size, 80, 10, device=device)
    audio = torch.randn(batch_size, 40, 96, device=device)
    geom = torch.randn(batch_size, 6, device=device)

    # 编码后 Token 数：12(V) + 20(F) + 20(A) = 52
    n_v, n_f, n_a = 12, 20, 20
    n_total = n_v + n_f + n_a
    ages = torch.linspace(0.4, 0.0, n_total, device=device).unsqueeze(0).repeat(batch_size, 1)
    events = torch.zeros(batch_size, n_total, device=device)
    events[:, -5:] = 0.8  # 模拟最近时刻发生接触事件

    rel = torch.ones(batch_size, n_total, device=device)
    rel[:, :n_v] = vis_rel  # 可调节视觉可靠性（模拟水雾遮挡）

    mask = torch.ones(batch_size, n_total, dtype=torch.bool, device=device)
    return vis, force, audio, geom, ages, events, rel, mask


def main():
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"=== 运行设备: {device} ===")

    # 1. 验证 E5 全部 6 种消融配置的前向与反向传播
    ablation_configs = {
        "1_no_geom": FusionConfig(geom_mode="none"),
        "2_geom_concat": FusionConfig(geom_mode="concat"),
        "3_no_event_bias": FusionConfig(use_event_bias=False),
        "4_no_reliability": FusionConfig(use_reliability_gate=False),
        "5_no_time_bias": FusionConfig(use_time_bias=False),
        "6_full_model": FusionConfig(),
    }

    print("\n--- [测试 1] 6 种消融配置前向/反向传播检查 ---")
    batch = make_dummy_batch(batch_size=4, device=device)
    labels = torch.randint(0, 4, (4,), device=device)

    for name, cfg in ablation_configs.items():
        model = GeometryEventReliabilityFusion(cfg).to(device)
        out = model(*batch)
        loss = torch.nn.functional.cross_entropy(out["logits"], labels)
        loss.backward()
        n_params = sum(p.numel() for p in model.parameters()) / 1e6
        print(f"[OK] {name:<18} | params={n_params:.2f}M | logits={tuple(out['logits'].shape)} | loss={loss.item():.4f}")

    # 2. 验证模态可靠性门控机制（模拟水雾遮挡：rho_V 从 1.0 降到 0.01）
    print("\n--- [测试 2] 视觉遮挡可靠性自适应转移检查 ---")
    full_model = GeometryEventReliabilityFusion(FusionConfig()).to(device).eval()
    with torch.no_grad():
        out_clear = full_model(*make_dummy_batch(1, device, vis_rel=1.0))
        out_foggy = full_model(*make_dummy_batch(1, device, vis_rel=0.01))
        w_clear = out_clear["modality_weights"][0].cpu().tolist()
        w_foggy = out_foggy["modality_weights"][0].cpu().tolist()
        print(f"清晰工况 (rho_V=1.00) 模态注意力 [V, F, A]: {[round(x, 4) for x in w_clear]}")
        print(f"水雾遮挡 (rho_V=0.01) 模态注意力 [V, F, A]: {[round(x, 4) for x in w_foggy]}")

    # 3. 50 Hz (<20 ms) 推理延迟基准测试（Batch=1，模拟在线推理）
    print("\n--- [测试 3] 在线推理耗时基准 (目标 < 20 ms / 50 Hz) ---")
    single_batch = make_dummy_batch(1, device, vis_rel=1.0)
    with torch.no_grad():
        # 预热
        for _ in range(20):
            _ = full_model(*single_batch)
        if device.type == "cuda":
            torch.cuda.synchronize()

        runs = 100
        t0 = time.perf_counter()
        for _ in range(runs):
            _ = full_model(*single_batch)
        if device.type == "cuda":
            torch.cuda.synchronize()
        avg_ms = (time.perf_counter() - t0) * 1000.0 / runs
        print(f"整窗全重算推理耗时 (12帧视觉+力+声+融合): {avg_ms:.2f} ms ({1000.0/avg_ms:.1f} Hz)")


if __name__ == "__main__":
    main()
