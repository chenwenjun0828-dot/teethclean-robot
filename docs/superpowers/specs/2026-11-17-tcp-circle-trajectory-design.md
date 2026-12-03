# TCP 自由空间圆轨迹与明文 JSON 导出

- 状态：已批准，已完成仿真验收
- 日期：2026-11-17

## 问题与目标

开发者希望在 MuJoCo 中让器械 TCP 画圆，导出 `trajectory.json`，再使用已有 UR7e 执行器进行真机圆度观察。本会话先确认建议参数：半径 10 mm、机器人基座 XY 平面、TCP 姿态固定、一圈约 20 s、圆心在可达且避碰的自由空间选择；随后明确批准本方案，依据见审核记录。

当前没有专门的圆轨迹生成入口，但已有 `Robot.solutions`、`plan_pose_sequence`、TOPPRA 时序、碰撞检查、位置仿真和明文 JSON 回放能力。当前工作区包含工具模型、硬件执行器及既有轨迹的他人修改，本次保留并按当前模型生成，记录模型文件指纹。

只读诊断：当前 home 附近的圆在 73 个离散姿态上均有连续最近 IK 解，现有碰撞检查均通过，最小采样间隙约 104.769 mm，末点关节误差约 2e-15 rad。该结果不是正式插值、动力学或真机验收。

## 范围

- 在 `planning/tools/circle_trajectory.py` 增加独立、可复用的自由空间诊断入口，复用现有规划、碰撞、控制与 JSON 数值实现。
- 在现有 `planning/` 测试布局增加圆轨迹针对性回归，在 `planning/README.md` 补充入口。
- 输出放在新的 `outputs/tcp_circle_20261117/` 运行目录，包括 `trajectory.json`、参考与验收报告、MuJoCo 预览图及使用说明；目录已存在且非空则换新目录。
- 不改变感知链路、牙龈路径、正式模型/配置、默认安全参数、JSON 契约或现有硬件执行器，不覆盖已有 employment 轨迹。
- 不连接或驱动真实机器人。真机运行由开发者使用既有执行器完成。

## 设计与接口

### 几何与坐标

采用当前场景的 `ur_scaler_tcp` site，保持当前模型 home 的 TCP 旋转矩阵。不是腕部或 `tool0` 原点。

以 MuJoCo `ur_base` 对应的 ROS `base_link` 轴为圆平面参考。内部世界位置用 m、关节用 rad、时间用 s，说明文件同时给出基座坐标 mm。

设 home TCP 位置为 p0，基座 X/Y 单位轴在 world 中为 ex/ey，r=0.01 m：

```text
c = p0 - r * ex
p(theta) = c + r * (cos(theta) * ex + sin(theta) * ey)
theta: 0 -> 2*pi
R(theta) = R_home
```

从基座 +Z 向 XY 平面看为逆时针，首末 TCP 位姿相同，首末关节角固定为同一个 home 数组。当前模型测得圆心 `base_link` 坐标约 `(0.121781562, -0.491973331, 0.328540132) m`；正式结果从模型重算，记录精确值和变换，不把该坐标当作现场实测值。`controller_base` 与 `base_link` 的既有 Rz(pi) 轴差异在说明中明确区分。

JSON 仅包含圆周运动；不额外加入进场和退场。已有执行器的自动就位行为保持不变，现场需检查就位路径。

### 求解、时序与导出

1. 均匀圆周采样，空间间距不大于 0.25 mm，固定姿态，复用现有 IK 选取与上一点连续的关节解，检查节点、边和首末同分支闭合；失败即拒绝。
2. 复用 `plan_pose_sequence` 和固定关节样条/TOPPRA。目标 20 s；TCP 速度上限 5 mm/s，关节速度/加速度沿用 `Config` 的 0.3 rad/s、0.8 rad/s²，角速度限制沿用 15 deg/s。若满足现有约束所需时间超过 20 s，则采用现有算法给出的更长时长并如实报告，不放宽限制。
3. 复用现有完整碰撞检查，包括工具/机器人与场景的检查，不使用 geometry-only 或无碰撞 checker。非接触测试不配置工作尖端接触豁免。
4. 将计划以不大于 0.01 s 的时距采样，包含所有必要的时序分段边界，保存每点 q/dq/ddq。首末速度、加速度为零。
5. 输出明文 JSON，顶层仅 `joint_names`、`points`。关节使用现有无 `ur_` 前缀的六关节顺序；每点仅 `positions`、`velocities`、`accelerations`、`time_from_start`，单位依次为 rad、rad/s、rad/s²、s。
6. 重新读取最终 JSON，通过现有 `MoveItPoints` 与五次 Hermite 实现重建实际发送曲线，对其进行几何、关节边界、运动速率和碰撞检查；用同一重建曲线运行现有 MuJoCo 位置控制仿真。报告与预览绑定最终 JSON 文件指纹。

### 方案选择

推荐固定 TCP 姿态的笛卡尔圆，直接隔离位置路径表现。让 TCP 姿态跟随圆周旋转会引入腕部运动及 TCP 标定误差的影响；只在关节空间插值若干点不能保证 TCP 为圆，因此不采用这两种方式。

自由空间圆使用独立诊断工具，不伪造 `PreparedRegion`、牙齿覆盖数据或牙龈来源指纹，不接入区域主流程，也不声称获得区域流程的 `execution_ready`。

## 兼容性与风险

- 兼容当前通用 `ur7e_saved_trajectory_executor.py --trajectory <path>`；不修改脚本，也不需要另生成执行器。交付说明提供离线 inspect、现场 check 与键盘 execute 命令，使用原始全部点及原速，不额外稀疏重采样。
- 本次 TCP 来自当前工具几何模型，既有文档明确其尚无实物 TCP 标定。模型或安装偏差、机器人几何标定误差以及现场控制器插值可影响真机路径；仿真圆度不能替代真机测量。
- 固定姿态可减少 TCP 偏置引入的变量，但不证明实体尖端位置已标定。现场需确认机器人、工具、工作空间及起点，仿真场景不代表现场障碍。
- 当前模型与执行器有未提交修改；报告记录实际输入指纹，既有修改不属于本次交付。

## 实施步骤

1. 实现独立圆参考/连续 IK/时序入口，复用既有权威实现。
2. 导出并重新加载明文 JSON，验证最终插值和速率边界。
3. 对最终 JSON 重建曲线运行碰撞与 MuJoCo 动力学检查，读取记录中的实际关节计算 TCP 圆度。
4. 导出 MuJoCo 预览和报告，补充使用说明与针对性回归。

## 验证与验收

- 输入参数有限且有效，半径为正；错误输入、不可达、碰撞或闭合分支不符均拒绝，失败报告不得标为成功。
- JSON 可被既有执行器离线 inspect 读取，时间从 0 严格递增，六关节顺序和单位正确，所有值有限，首末关节相等至 1e-8 rad，首末 q/dq/ddq 满足闭合及停止条件。
- 最终 JSON 五次插值在每个间隔至少检查 1/4、1/2、3/4 点及端点，并叠加既有扫掠采样；相对预定圆心的最大半径误差和离平面误差分别不超过 0.05 mm，固定姿态误差不超过 0.1 deg。验证完整一圈及方向，不能仅靠圆拟合掩盖圆心偏移。报告注明属于采样验证，不是连续解析上界。
- 最终插值复用现有连续关节边界/导数界检查，满足本方案速率限制，现有碰撞检查通过。
- MuJoCo 动力学返回 completed，既有保护通过；从实际关节记录重算 TCP，最大半径和离平面误差分别不超过 0.5 mm，同时报告实际位置/姿态跟踪误差及首末实际 TCP 偏差。失败则保留诊断并停止交付成功声明，不改保护或放宽验收。
- 人工查看 MuJoCo 预览，确认末端及圆周可见；同时交付原始 JSON 重放命令。
- 运行新增针对性回归、相关 fixed-path 与工具模型回归、硬件 JSON 读取相关回归，以及 `git diff --check`；交付列出实际命令与结果。
- `hardware_validated=false`：本次不测量也不承诺真机圆度。

## 回退方式

本次不覆盖任何现有轨迹、模型或配置。失败时保留新运行目录中的失败报告；只撤销本次新增工具、测试和文档改动即可，不触及其他开发者修改。一次性诊断代码仅在仓库外或内存运行，不加入正式源码。

## 审核记录

- 开发者已确认建议圆参数，依据为本会话“按建议参数”。
- 开发者于 2026-11-17 在本会话回复“实施”，批准上述完整方案范围、速率限制与验收标准。

## 实施与验收记录

- 交付目录：`outputs/tcp_circle_20261117/`，最终 `trajectory.json` 为 2021 点、20.0 s；半径 10 mm、基座 XY 平面、固定姿态、逆时针一圈，首末关节相同且停止。
- 实际生成命令：`.\.venv\Scripts\python.exe -m planning.tools.circle_trajectory --out outputs/tcp_circle_20261117`，返回成功，报告 `simulation_validated`。
- 最终 JSON SHA256：`140e734819fe906ac584851591bcaea5dacae21b81e295daf91ed71f430906f9`。
- 最终插值圆度检查 16161 个时刻：最大半径误差 0.000305214 mm、离平面误差 0.000007201 mm；扫角 2*pi，首末 TCP 误差小于 1e-10 mm，固定姿态检查通过。均为采样结果。
- 最终插值碰撞检查 18180 次，最小间隙 104.767531 mm；最大采样 TCP 速度 3.147838 mm/s，关节速度/加速度 Bernstein 界及连续位置边界检查通过。
- MuJoCo 位置动力学 completed，最大 TCP 跟踪误差 0.009153 mm，实际最小间隙 104.767339 mm。实际关节日志及末态重算共 1007 个 TCP：最大半径误差 0.000317095 mm、离平面误差 0.000306830 mm、首末 TCP 偏差 0.001803688 mm，均通过本方案标准。
- 人工查看 `preview.png`，圆周和当前器械尖端可见。`README.md` 包含原始 JSON 回放及现场运行命令。
- 回归命令：`.\.venv\Scripts\python.exe -m unittest planning.test_circle_trajectory planning.test_fixed_path planning.test_tool_mount tests.test_moveit_hardware -q`，44 项通过。现有 Matplotlib/Pyparsing 弃用提示未导致测试失败。
- 独立执行器离线检查：`.\.venv\Scripts\python.exe control/employment/2026_11_16/ur7e_saved_trajectory_executor.py inspect --trajectory outputs/tcp_circle_20261117/trajectory.json`，返回 `offline_checks_passed`，未尝试发送运动。
- 与方案无实质范围差异，未修改核心共享实现、工具模型或硬件执行器。未连接真机，`hardware_validated=false`。
