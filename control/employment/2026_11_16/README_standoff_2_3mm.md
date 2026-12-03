# 离牙面 2 mm / 3 mm 追加轨迹

这两个版本分别存放在子目录中，原目录的 1 mm 轨迹保持不变。三个版本统一使用根目录通用执行脚本。

| 离面距离 | 子目录 | 点数 | 原速时长 |
| --- | --- | ---: | ---: |
| 1 mm（原版本） | 当前目录 | 16126 | 126.029535378 s |
| 2 mm | `standoff_2mm/` | 16119 | 126.479451916 s |
| 3 mm | `standoff_3mm/` | 16131 | 126.969174236 s |

子目录各保留 `trajectory.json`，重复脚本已归档并移除。工作站使用根目录唯一的 `ur7e_saved_trajectory_executor.py`，通过 `--trajectory` 选择文件；不进行 SHA256 验证，也不要求轨迹文件固定命名。

模型和 TCP 均沿用最终确认的 `scaler_1116.STL` 版本。姿态角 `35/-20/15` 度，工作区半径 2 mm、负间隙阈值 -0.5 mm、连续局部严格姿态，以及速度参数均与当前 1 mm 版本一致；仅离面距离分别改为 2 和 3 mm。离面沿牙面参考法向，不是沿全局 Z 轴偏移。两份轨迹分别重新求解关节解、时序和导数。

执行器与最新 1 mm 脚本使用相同逻辑：自动直线就位采用现场 MoveIt 时间参数化，不增加六关节显式加速度上限要求。按 S 开始、空格停止；主轨迹倍速规则沿用原版本。完整工作站准备和操作说明见同级 `README.md`。

## 工作站使用

在当前交付目录运行。例如 2 mm：

```bash
python3 ur7e_saved_trajectory_executor.py inspect --trajectory standoff_2mm/trajectory.json
python3 ur7e_saved_trajectory_executor.py check --trajectory standoff_2mm/trajectory.json --out logs/check_2mm_001
python3 ur7e_saved_trajectory_executor.py execute --trajectory standoff_2mm/trajectory.json --keyboard --out logs/run_2mm_001
```

使用 3 mm 时将 `--trajectory` 改为 `standoff_3mm/trajectory.json`；每次日志使用新目录。使用原 1 mm 时选择 `trajectory.json`。

## 仿真查看

在项目根目录运行，2 mm：

```powershell
.\.venv\Scripts\python.exe -m planning.view --plan outputs/scaler_1116_standoff_2_3mm_20261116/standoff_2mm/planning --speed 1 --paused
```

3 mm：

```powershell
.\.venv\Scripts\python.exe -m planning.view --plan outputs/scaler_1116_standoff_2_3mm_20261116/standoff_3mm/planning --speed 1 --paused
```

空格播放/暂停，N/P 切换路点，R 重播。查看工作段可加 `--time 60`。仿真查看不连接真机。

## 核对记录

轨迹生成输出位于 `outputs/scaler_1116_standoff_2_3mm_20261116/`，当时核对记录为其 `acceptance.json`。两份均通过连续 IK、轨迹几何/速率、ROS 五次插值、沿线和进退场审计；明文 JSON 的全部位置、速度、加速度、时间与各自导出一致，首末关节角一致且静止。当时分别配套的脚本已经被单个通用脚本取代；通用脚本验证见 `outputs/ur7e_shared_executor_20261116/`。

三个 JSON 和正式模型文件保持不变。未检查碰撞、动力学，未运行真机。来源 session 的现场标定限制保持，规划仍为 `geometry_only`、`execution_ready=false`。

方案及本次参数追加记录：`docs/superpowers/specs/2026-11-16-replace-scaler1116-model-and-geometry-trajectory-design.md`。
