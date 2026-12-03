# 当前牙模与实测 TCP：四档完整几何轨迹

2026-12-01 生成，目录日期沿用获批的 20261130 批次交付约定。
使用 session `20261130_162655`、洁牙器 1124 组合模型，以及 UR 法兰坐标系中的实测 TCP
`[-6.58, -2.09, 229.47] mm`。四组均已完成直线进场、连续沿线、关节空间返程，回到原始六关节角。

这些是 **geometry_only 仿真研究轨迹**：沿线、插值、关节限位及速率审计通过；未验证碰撞、动力学、接触力或实机精度。
`execution_ready=false`、`hardware_execution_ready=false`、`robot_execution_allowed=false` 保持不变。
通用执行器的离线 `inspect` 通过只说明文件可读取，不构成真机运动许可；本次没有连接机器人。

| 离面 | JSON 点数 | 进场/s | 沿线/s | 返程/s | 总时长/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0 mm | 23587 | 50.760 | 84.023 | 71.238 | 206.021 |
| 1 mm | 23618 | 50.756 | 84.412 | 71.321 | 206.489 |
| 2 mm | 23661 | 50.760 | 85.285 | 71.401 | 207.446 |
| 3 mm | 23666 | 50.745 | 85.768 | 71.478 | 207.991 |

离面沿牙面参考法向偏置，单位 mm。沿用旧交付的连续严格姿态 `35/-20/15°`、清扫速度上限 `1 mm/s`、
进退场 TCP 速度上限 `150 mm/s`、关节速度 `0.3 rad/s`、加速度 `0.8 rad/s²`、姿态速率界 `15°/s`，
以及原采样、接触参数和 1 mm 端部裁剪。每组裁剪后的 1853 个沿线目标完整连通，保留原区域长度的 96.336%。
Config 相比旧交付仅离面值及显式 `return_mode=joint_home` 不同；牙模批次和工具按本次批准更新。

返程策略经开发者批准为 `straight_tcp_entry_joint_home_return_v1`：
进场 TCP 走直线、姿态最短 Slerp；返程逐关节使用停稳端点的五次曲线，TCP 不保证直线。
原始直线返程会使第 4/6 轴各多一周，无法闭合到原关节角，相关失败证据保留。
起终关节均为 `[-72.78, -111.37, -101.82, -30.36, 134.63, -144.64]°`。
进场、沿线、返程连接点均停稳且 C2 连续。

## MuJoCo 仿真预览

在项目根目录 `C:\Users\Administrator\Desktop\teethclean robot` 的 PowerShell 中运行：

```powershell
.\.venv\Scripts\python.exe -m planning.view --plan outputs/scaler_1124_complete_paths_20261201/joint_home/standoff_1mm/planning --speed 5 --distance 0.5
```

把 `standoff_1mm` 改为 `standoff_0mm`、`standoff_2mm`、`standoff_3mm` 切换；`--speed 1` 按原速播放。
空格暂停/继续，`N/P` 逐路点，`R` 回起点，鼠标调整视角；可加 `--paused` 启动时暂停。
此命令重放保存的关节轨迹，不连接真机，不运行动力学控制验收。四组已实际加载并渲染截图。
预览需要仓库中的原始 outputs 规划目录和相同模型、session；不要用只含关节 JSON 的目录代替 `--plan`。

## 文件与离线读取

`standoff_0mm/trajectory.json` 至 `standoff_3mm/trajectory.json` 均为与旧交付一致的明文格式：
`joint_names` 和 `points`，每点包含 `positions`、`velocities`、`accelerations`、`time_from_start`，单位为 rad、rad/s、rad/s²、s。
六关节顺序为 shoulder_pan、shoulder_lift、elbow、wrist_1、wrist_2、wrist_3（名称均带 `_joint` 后缀）。
采样间隔不超过 0.01 s，保留原始路点和时序边界。根目录只有一份通用脚本，无内嵌轨迹数据。

```powershell
.\.venv\Scripts\python.exe control/employment/2026_11_30/ur7e_saved_trajectory_executor.py inspect --trajectory control/employment/2026_11_30/standoff_1mm/trajectory.json
```

四档明文数据的时间、位置、速度、加速度已与各自带来源审计的原始导出逐项核对；时间严格递增、全部有限、起终六关节完全一致，起终速度与加速度精确为零。
ROS 纳秒时间量化前保留阶段停稳端点，审计在实际发出的路点时刻检查，不放宽静止或插值容差。
四份 JSON 的来源及 SHA-256 见 `delivery_manifest.json`。

## 证据与验证

正式规划、原始导出、打包、inspect 和预览截图：
`outputs/scaler_1124_complete_paths_20261201/joint_home/standoff_<0..3>mm/`。
最终原始导出位于 `ros_export_exact_stops/`，明文打包证据位于 `plain_pack_exact_stops/`；早期失败导出保留在 `ros_export/`。
汇总：`outputs/scaler_1124_complete_paths_20261201/joint_home/delivery_validation.json`。
四组已通过严格沿线、自由段、实际插值速率及 ROS 导出审计，通用脚本 `inspect` 均为 `offline_checks_passed`。

planning 回归 163 项通过；导出/执行器相关回归 103 项通过，纳秒端点修复相关回归 45 项通过。
根回归最终运行 503 项，仍有既有 8 个失败（含子测试）、1 个跳过：一个 session 高度预期和工作接触几何用例；未以修改保护或测试预期消除失败。
pipeline dry-run 与 `git diff --check` 通过。实际日志位于本任务 `verification/`。

审批依据：
[TCP 适配与导出](../../../docs/superpowers/specs/2026-11-30-tcp-fit-tool-and-four-standoff-export-design.md)、
[连续 IK 周回修复](../../../docs/superpowers/specs/2026-11-30-continuous-ik-turn-representation-design.md)、
[关节返程](../../../docs/superpowers/specs/2026-12-01-complete-path-return-policy-design.md)。
TCP 模型调整程序为 `assets/tools/fit_tool_tcp.py`，使用方式见 `assets/simulation/README.md`；修改 TCP 后必须重新规划，当前轨迹不可沿用到新模型。
