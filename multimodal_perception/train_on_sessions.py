from pathlib import Path
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader

from async_session_dataset import AsyncSessionDataset
from fusion_model import FusionConfig, GeometryEventReliabilityFusion
from train_eval_benchmark import evaluate_model, set_seed


def main():
    set_seed(42)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    root = Path("data/multimodal_sessions")

    print(f"=== 加载磁盘异步会话数据 (设备: {device}) ===")
    train_ds = AsyncSessionDataset([root / "day1"], stride_steps=2)
    val_ds = AsyncSessionDataset([root / "day2"], stride_steps=2)
    test_ds = AsyncSessionDataset([root / "day3"], stride_steps=2)
    print(f"滑窗样本数 | Train(day1): {len(train_ds)} | Val(day2): {len(val_ds)} | Test(day3): {len(test_ds)}")

    train_loader = DataLoader(train_ds, batch_size=32, shuffle=True)
    val_loader = DataLoader(val_ds, batch_size=32, shuffle=False)
    test_loader = DataLoader(test_ds, batch_size=32, shuffle=False)

    configs = {
        "No_Geom_Baseline": FusionConfig(geom_mode="none"),
        "Full_Model": FusionConfig(),
    }

    for name, cfg in configs.items():
        model = GeometryEventReliabilityFusion(cfg).to(device)
        opt = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)
        best_f1, best_state = -1.0, None

        for ep in range(1, 16):
            model.train()
            for batch in train_loader:
                *inputs, y = [x.to(device) for x in batch]
                opt.zero_grad()
                loss = F.cross_entropy(model(*inputs)["logits"], y, label_smoothing=0.05)
                loss.backward()
                opt.step()

            val_res = evaluate_model(model, val_loader, device)
            print(
                f"  [{name}] epoch {ep:02d}/15  val Macro-F1={val_res['macro_f1']:.4f}  Acc={val_res['acc']:.4f}",
                flush=True,
            )
            if val_res["macro_f1"] > best_f1:
                best_f1 = val_res["macro_f1"]
                best_state = {k: v.cpu().clone() for k, v in model.state_dict().items()}

        model.load_state_dict(best_state)
        if name == "Full_Model":
            ckpt_path = Path("outputs/checkpoints/full_model_best.pt")
            ckpt_path.parent.mkdir(parents=True, exist_ok=True)
            torch.save(best_state, ckpt_path)
            print(f"[保存权重] {ckpt_path.resolve()}  (day2 best Macro-F1={best_f1:.4f})")
        test_res = evaluate_model(model, test_loader, device)
        print(
            f"\n[{name}] 独立测试集(day3)结果:\n"
            f"  Macro-F1 = {test_res['macro_f1']:.4f} | Acc = {test_res['acc']:.4f} | ECE = {test_res['ece']:.4f}\n"
            f"  混淆矩阵:\n{test_res['cm']}"
        )


if __name__ == "__main__":
    main()
