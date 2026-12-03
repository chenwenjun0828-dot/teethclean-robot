# 离面 0 mm 轨迹

`trajectory.json` 共 16117 点，原速时长约 125.611 s。沿用最终 `scaler_1116.STL` 和 TCP、姿态角 35/-20/15 度、工作区半径 2 mm、负间隙阈值 -0.5 mm、连续局部严格姿态，只将离面偏置改为 0 mm。重新求解 IK 和时序，包含进场、沿线运动及返回原起点。

在上一级 `2026_11_16` 目录使用现有唯一的通用执行脚本。离线读取检查：

```bash
python3 ur7e_saved_trajectory_executor.py inspect --trajectory standoff_0mm/trajectory.json
```

现场运行方法及前提见上一级 `README.md`，选择本轨迹的命令为：

```bash
python3 ur7e_saved_trajectory_executor.py execute --trajectory standoff_0mm/trajectory.json --keyboard --out logs/run_0mm_001
```

0 mm 表示当前参考曲线不增加法向离面偏置，不能保证实物零间隙或接触力。离线几何、速率和导出插值检查通过；未验证碰撞、动力学或真机，来源坐标限制仍保留。

规划和验收记录：`outputs/scaler_1116_standoff_0mm_20261116/`。在项目根目录查看仿真：

```powershell
.\.venv\Scripts\python.exe -m planning.view --plan outputs/scaler_1116_standoff_0mm_20261116/planning --speed 1 --paused
```
