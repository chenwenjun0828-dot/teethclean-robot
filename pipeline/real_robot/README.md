# 配准结果一键生成四档 UR7e 轨迹

在项目根目录使用项目虚拟环境。日常只传感知同学发布的 **optical session 目录**。路径含空格时保留引号。

```powershell
$py = ".\.venv\Scripts\python.exe"
$session = "assets/perception/sessions/20261130_162655"
& $py -m pipeline.real_robot $session
```

入口始终离线，不运行 ROS、控制器或相机。它自动生成新的 `outputs/real_robot/<批次>_<时间>_<编号>/`，启动时打印路径。通过所有检查时复制其中的 `robot_package/` 即可，工作站使用包内说明。

**当前仓库中的示例无法取得真机放行。** 规划记录为 `simulation_only=true`，session 记录为 `robot_execution_allowed=false`，示例相机的现场 TF 也未核验。完整仿真通过仍受这些条件限制。不得修改来源记录绕过限制。

## 交接与参数

请整体保留 `planning_input_manifest.json`、`robot_joint_observation.json`、双颌变换、目标区域的 `PreparedRegion`、基座几何和清单引用的配准与标定来源。单个配准矩阵、点表或子区域目录不足以恢复场景。使用现有 `color_optical` 发布格式，详见 [session 说明](../../perception/sessions/README.md)。

[real_robot.json](../../config/real_robot.json) 管理 `jaw`、`region`、`planning_mode`、`pose_angles_deg` 和 `standoffs_mm`。默认下颌前区 `outer_front`，`simple` 姿态角为 6.37、13.26、−0.4 度。这是仿真试验工况。当前版本不支持旧的 `bounded_wrist` 参数。与 12 月 1 日交付使用相同的文件布局，新规划的轨迹与点数会变化。

一次固定生成 0、1、2、3 mm 四档。每档独立规划和验证进场、沿线和返程，保留原速和最大 10 ms 点间隔。0 mm 为 `contact` 几何目标，未实现恒力控制。其余档为 `non-contact`。离面距离以 mm 计，世界和基座位置以 m 计。JSON 的六关节位置、速度、加速度与时间单位依次为 rad、rad/s、rad/s²、s。

## 从配准到真机执行的完整流程

整条链路由离线规划机上的批处理（阶段 1～3）与真机工作站上的受保护执行（阶段 4）组成：

```text
[离线规划机]
  1. 读取配准 session + config/real_robot.json 并校验完整度与 SHA256
       │
  2. 对 0、1、2、3 mm 逐档独立规划（IK、避碰、进出场、TOPPRA 时序、动力学）并导出五次样条轨迹
       │
  3. 复核四档指纹与审计 -> 打包 MoveIt / ur_rtde 双执行器 -> 隔离子进程离线 inspect -> 原子发布 robot_package/
       │
  (人工核对 delivery_manifest.json 与现场授权后，拷贝 robot_package/ 到控机)
       ▼
[真机工作站]
  4. inspect（离线验文件）-> check（只读验机器人）-> execute（状态机保护下执行与停机确认）
```

### 阶段 1：配准结果与参数校验

运行 `python -m pipeline.real_robot <session目录>` 后，`sources.py` 先执行静态校验，缺项或越界会在启动规划前直接中止：

1. 读取 [real_robot.json](../../config/real_robot.json)，强制只接受 `jaw`、`region`、`planning_mode`、`pose_angles_deg`、`standoffs_mm` 五项，且 `standoffs_mm` 必须为 `[0, 1, 2, 3]`。
2. 计算 `planning_input_manifest.json` 的 SHA256，校验并加载 `robot_joint_observation.json`（拍摄关节角）、上下颌扫描变换链（`mandibular`/`maxillary`）以及目标区域的 `PreparedRegion`。

### 阶段 2：四档独立规划与轨迹导出

`workflow.py` 为每次运行创建全新的 `outputs/real_robot/<批次>_<时间>_<编号>/`，按 0、1、2、3 mm 依次执行（各档独立，不会用平移/复制替代）：

1. **无头规划**：调用 `planning` 恢复当前批次的双颌位姿和拍摄关节，在严格姿态审计（`--orientation-audit strict`）和完整检查模式（默认 `full`）下完成三角度姿态搜索、连续 IK、完整工具与双颌网格避碰、进场/沿线/返程拼接、关节样条与 TOPPRA 时序及动力学验证。
2. **规划复核**：`check_plan` 核对 `request.json` 与 `planning_report.json` 中的 session 路径、清单哈希、档位参数、运动模式（0 mm 为 `contact`，其余为 `non-contact`）、`execution_ready`/`fast_dynamics_verified` 状态及 `trajectory.npz` 指纹。
3. **轨迹导出**：调用 `control.hardware.ros_export.export_plan` 导出最大 10 ms 点间距、原速、保留起止静止（零速零加速度）与标准 6 轴 `UR_JOINTS` 顺序的五次 Hermite 轨迹，并生成插值审计与 `execution_blockers`。若默认模式下存在任何阻断项，该档标记为 `blocked`。

### 阶段 3：双执行器校验与原子打包

仅当四档全部状态为 `exported` 时，`delivery.py` 才进入打包阶段（任一档失败或受阻均不发布残缺包）：

1. 复核四档的规划指纹、导出快照哈希、来源门禁、轨迹/进返程审计，确认四档共享同一 session/场景/工具/口腔设置且四条轨迹互不重复。
2. 分别生成 ROS/MoveIt 脚本（`ur7e_saved_trajectory_executor.py`）和无 ROS 的 `ur_rtde` 脚本（`ur7e_ur_rtde_trajectory_executor.py`），验证四档生成的脚本逐字节一致后，根目录各只保留一份，并逐点核对明文 `standoff_<n>mm/trajectory.json` 与导出数据一致。
3. 启动隔离 Python 子进程，分别用两个脚本对四档 JSON 执行离线 `inspect`，确认返回 `offline_checks_passed`、`motion_sent=false` 且点数与时长完全匹配。
4. 写出 `delivery_manifest.json` 与包内 `README.md`，全部通过后通过同文件系统重命名一次性发布 `robot_package/`。

### 阶段 4：真机工作站执行逻辑

将 `robot_package/` 拷贝到工作站并核对 `delivery_manifest.json` 的批次与 SHA256 后，ROS/MoveIt（Linux）与 `ur_rtde`（Windows / Linux，无 ROS）共用相同的明文轨迹和三段式执行逻辑：

1. **`inspect`（离线验文件）**：不联网、不依赖 ROS 或 `ur_rtde`，仅用 Python 3 + NumPy 校验 JSON 结构、6 轴关节名、严格单调时间戳和起止静止条件。
2. **`check`（只读验机器人）**：
   - MoveIt 版仅订阅 `/joint_states`；`ur_rtde` 版**仅实例化 `RTDEReceiveInterface`，绝不实例化 `RTDEControlInterface`**，从接口层面杜绝意外发指令。
   - 检查连接、数据新鲜度（`state_timeout_s = 1.0 s`）、机器人模式 `RUNNING (7)` 与安全模式 `NORMAL (1)`（`ur_rtde`）、关节静止（`|dq| <= 0.01 rad/s`）及首点误差（`|q - q[0]| <= 0.01 rad`）。全部通过返回 `read_only_checked`；首点偏差且开启 `--auto-start` 返回 `alignment_required`；传入 `--no-auto-start` 则拒绝。
3. **`execute`（受保护执行状态机）**：
   - **`preflight` 预检**：连接控制接口，连续 `settle_s`（`0.2 s`）确认状态新鲜、安全模式正常、机械臂静止（`--no-auto-start` 时同时要求已在首点容差内）。
   - **`waiting_start` 键盘待命（`--keyboard`）**：清空提前误按的 `S`，持续监测机械臂未漂移且静止；操作员按 `S` 后才进入下一步，任意时刻按 `Space` 立即取消或停机（不可代替实体急停）。
   - **`after_start` 启动前复核**：再次比对轨迹 JSON 原始字节（防止等待期间文件被修改），确认仍静止在观察起点且无停止信号。
   - **`alignment` 自动就位（仅当首点超差且未禁用 `--auto-start`）**：MoveIt 版规划并执行笛卡尔直线就位；`ur_rtde` 版生成低速起止零速五次关节样条（默认限速 `0.1 rad/s`、`0.1 rad/s²`，**无环境避碰检查**）移至首点。到达后均须连续 `0.2 s` 确认停稳在首点容差内才进入主轨迹。现场默认推荐使用 `--no-auto-start`，由人工确认就位后再启动。
   - **`main` 主轨迹执行**：
     - MoveIt 版向 `ExecuteTrajectoryAction` 发送整条五次样条，由底层 UR 驱动插值跟踪。
     - `ur_rtde` 版按固定周期 `control_dt_s`（默认 `0.002 s`，对应 UR e-Series 500 Hz）实时对同一五次 Hermite 样条求值并调用 `servoJ(q_cmd, 0, 0, dt, lookahead_time=0.1, gain=300)`，每周期通过 `initPeriod`/`waitPeriod` 对齐节拍，同时检查连接、机器人/安全模式、实时跟踪误差（`|q_actual - q_cmd| <= 0.05 rad`）与空格急停，日志按 `0.02 s` 降采样写入 `states.jsonl`。
   - **`settling` 终点停稳与 `finally` 兜底停机**：轨迹完成后调用 `servoStop`（或等待 Action 结束），连续 `0.2 s` 确认新时间戳下静止且在终点容差内，标记 `completed`；任意阶段发生故障、按 `Space` 或 `Ctrl+C`，立即调用 `servoStop` + `stopScript`（或 `cancel_goal` + `group.stop`）并轮询确认真实停稳，最终写入 `run_report.json` 并断开连接。

#### 工作站常用命令示例

Windows 控机使用 `ur_rtde`（无 ROS，需 Python 3、NumPy、`ur_rtde`；如控机为 125 Hz 可追加 `--rtde-frequency-hz 125 --control-dt-s 0.008`）：

```powershell
$file = "standoff_1mm/trajectory.json"
$ip = "192.168.1.102"
python ur7e_ur_rtde_trajectory_executor.py inspect --trajectory $file
python ur7e_ur_rtde_trajectory_executor.py check --trajectory $file --robot-ip $ip --out ..\check_rtde_001
python ur7e_ur_rtde_trajectory_executor.py execute --trajectory $file --robot-ip $ip --keyboard --no-auto-start --out ..\run_rtde_001
```

Linux 工作站使用 ROS 1 + MoveIt：

```bash
file=standoff_1mm/trajectory.json
python3 ur7e_saved_trajectory_executor.py inspect --trajectory "$file"
python3 ur7e_saved_trajectory_executor.py check --trajectory "$file" --out ../check_001
python3 ur7e_saved_trajectory_executor.py execute --trajectory "$file" --keyboard --no-auto-start --out ../run_001
```

## 结果判读

| 文件或状态 | 含义 |
| --- | --- |
| `pipeline_report.json` | 运行状态、有效设置、session 指纹、逐档状态、失败阶段、点数、时长与执行阻断项 |
| `planning/standoff_<n>mm/` | 各档的规划输入、轨迹与检查报告，可分别回放 |
| `ros_export/standoff_<n>mm/` | 导出原包和插值审计，本机保留用于追溯 |
| `package_created` | 全部四档通过完整规划、来源检查和独立脚本核对，发布 `robot_package/`。现场检查与授权仍然独立 |
| `blocked` 或 `failed` | 退出码 2。查看总报告和对应档的 `planning_report.json` 或 `failure.json`，不会发布不完整的工作站包 |
| `offline_unverified` | 仅兼容测试完成，禁止真机执行 |

工作站包根目录同时提供两个通用执行器，共用 `standoff_0mm/trajectory.json` 到 `standoff_3mm/trajectory.json`：
- `ur7e_saved_trajectory_executor.py`：ROS 1 + MoveIt 执行器（Linux 工作站）。
- `ur7e_ur_rtde_trajectory_executor.py`：无 ROS 的 `ur_rtde` 执行器（支持 Windows / Linux，`inspect` 无需安装 `ur_rtde`，`check`/`execute` 需指定 `--robot-ip`）。

根目录另有 `README.md` 和 `delivery_manifest.json`（含 `script` 与 `ur_rtde_script` 的 SHA256）。四档各自独立，执行器不会核实原始配准来源，应核对清单的批次、检查范围和 SHA256。现场自动就位如发生，属于保存路径之外的额外运动。

## 仅检查 12 月 1 日同款明文格式

以下为显式的独立自碰撞测试，不会从完整检查失败自动切换。它只输出 `offline_unverified/`，不能证明牙面避碰、动力学或硬件就绪。不要把它作为真机执行包。

```powershell
& $py -m pipeline.real_robot $session --offline-self-collision
```

按启动时打印的路径设置 `$run` 后，可离线核对 1 mm 档或打开该档的仿真回放。

```powershell
& $py "$run/offline_unverified/ur7e_saved_trajectory_executor.py" inspect --trajectory "$run/offline_unverified/standoff_1mm/trajectory.json"
& $py "$run/offline_unverified/ur7e_ur_rtde_trajectory_executor.py" inspect --trajectory "$run/offline_unverified/standoff_1mm/trajectory.json"
& $py -m planning.visualization.view --plan "$run/planning/standoff_1mm"
```

## 回归

```powershell
& $py -m unittest tests.test_ur_rtde_hardware tests.test_real_robot_pipeline tests.test_perception_session tests.test_ros1_hardware tests.test_moveit_hardware tests.test_moveit_alignment tests.test_keyboard_hardware -q
```
