# 为交付轨迹新增不依赖 ROS 的 `ur_rtde` 独立执行脚本

- 状态：已批准实施（仅离线与 Mock 验证）
- 问题与目标：
  - **当前行为**：`control.hardware.standalone_pack` 仅支持 `protected` 与 `moveit` 两种后端；`pipeline.real_robot` 打包输出的工作站目录（`robot_package/` 或 `offline_unverified/`）根目录只包含一个 ROS 1 + MoveIt 执行脚本 `ur7e_saved_trajectory_executor.py`，工作站必须配置 ROS 1 与 MoveIt 才能执行保存的明文轨迹（`standoff_0mm/trajectory.json` ~ `standoff_3mm/trajectory.json`）。
  - **问题证据**：当前 [standalone_pack.py](../../control/hardware/standalone_pack.py) 的 `build_standalone_script` / `pack_standalone` 仅接受 `backend in ('protected', 'moveit')`，且 [delivery.py](../../pipeline/real_robot/delivery.py) 仅调用 `pack_standalone(..., backend='moveit', format='plain')` 输出单一 MoveIt 脚本，无法在未部署 ROS/MoveIt、仅安装 Python 与 `ur_rtde` 的 UR7e 控机上直接执行轨迹。
  - **预期结果**：
    1. 在 `control.hardware` 新增无 ROS 依赖的 `ur_rtde` 独立执行运行时与打包后端（`backend='ur_rtde'`，复用现有明文 `trajectory.json` 格式，不改变规划和轨迹数据）。
    2. 在 `pipeline.real_robot` 生成的交付包中，与现有 MoveIt 脚本并存地输出该无 ROS 执行脚本 `ur7e_ur_rtde_trajectory_executor.py`，经离线 `inspect` 与哈希一致性校验后随交付包原子发布。
    3. 保持全程离线打包、来源门禁不变、不向真机发指令，不破坏现有 ROS/MoveIt 与 `protected` 后端入口及测试。

## 范围

- **涉及模块/文件**：
  - `control/hardware/ur_rtde_runtime.py`（新增）：`ur_rtde` 独立执行器运行时（`UrRtdeBackend`、实时 `servoJ` 闭环控制、只读 `check`、离线 `inspect`、停机确认与 CLI 入口）。
  - `control/hardware/standalone_keyboard.py`（调整）：保留原有 Linux POSIX 前台 TTY 逻辑不变，补充 Windows 交互式控制台支持（`msvcrt.kbhit()` / `msvcrt.getwch()`），使 Windows 控机可直接支持 `--keyboard`（`S` 启动 / `Space` 停机）。
  - `control/hardware/standalone_plain.py`（调整）：提取明文轨迹加载、五次样条求值、重采样、重计时与 Bernstein 速度/加速度界限审计为公共类，供 `moveit_runtime.py` 与 `ur_rtde_runtime.py` 共同复用，避免重复实现。
  - `control/hardware/moveit_runtime.py`（轻量适配）：复用共享明文轨迹类，保持 `MoveItPoints` 名称与对外行为完全等价。
  - `control/hardware/standalone_pack.py`（调整）：支持 `backend='ur_rtde'`（要求 `format='plain'`），静态拼接生成单文件 `ur7e_ur_rtde_trajectory_executor.py`，并用 AST 强制断言零 ROS 及零项目内部包导入。
  - `control/hardware/__main__.py`（调整）：`standalone-pack --backend` 增加 `ur_rtde` 选项（默认仍为 `protected`）。
  - `pipeline/real_robot/delivery.py`（调整）：交付包中同步生成、哈希校验并离线 `inspect` `ur7e_ur_rtde_trajectory_executor.py`，在 `delivery_manifest.json` 和包内 `README.md` 中补充该脚本记录与用法。
  - `tests/test_ur_rtde_hardware.py`（新增）：`ur_rtde` 运行时、静态打包、零 ROS 依赖、Mock 控制/故障/停机与键盘交互的单元测试。
  - `tests/test_real_robot_pipeline.py`（调整）：补充双脚本交付、manifest 字段、脚本哈希一致性和离线 `inspect` 回归测试。
  - 文档更新：`pipeline/real_robot/README.md`、`control/hardware/ARCHITECTURE.md`、`control/hardware/README.md`。
- **本次不涉及的内容**：
  - 不修改 `perception/`、`planning/`、`control/position/`、`control/force/` 算法、参数、碰撞/动力学检查或轨迹导出格式。
  - 不改变现有来源放行规则（`simulation_only`、`robot_execution_allowed`、`camera_verified` 等门禁保持原样，不绕过任何执行阻断项）。
  - 不在项目依赖 `requirements.txt` 中强制引入 `ur-rtde`（`ur_rtde` 仅在目标工作站运行 `check`/`execute` 时延迟导入；打包机与离线 `inspect` 只需 Python 3 + NumPy）。
  - 不实现恒力控制（0 mm 仍为位置控制几何目标）或自动连接真实 UR7e。

## 设计

### 1. 数据契约、单位与关节顺序

- **输入文件**：直接复用现有明文 JSON（`{"joint_names": [...], "points": [{"positions", "velocities", "accelerations", "time_from_start"}]}`），不新增额外轨迹文件。
- **单位约定**：关节位置 `rad`，关节速度 `rad/s`，关节加速度 `rad/s²`，时间 `s`（纳秒取整严格递增，起止点速度与加速度均为 0）。
- **关节顺序映射**：`ur_rtde` 的 `getActualQ()`、`getActualQd()`、`servoJ()` 固定使用 UR 控制器 6 轴顺序 `UR_JOINTS`（`shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint`）。
  - 运行时强制校验 `joint_names` 与 `UR_JOINTS` 为 6 元素一一映射；若 JSON 中顺序不同，显式按 `UR_JOINTS` 重排后再进行插值、误差比较和下发，绝不隐式按数组下标假设顺序。

### 2. 控制方式与执行器子命令设计（`ur_rtde_runtime.py`）

提供与现有 MoveIt 脚本一致的三段式 CLI 子命令：

1. **`inspect --trajectory <file> [--speed-factor F] [--sample-points N] [--joint-velocity-limits ...] [--joint-acceleration-limits ...]`**
   - 纯离线检查，**不导入 `rtde_receive` / `rtde_control`**，不联网。
   - 校验 JSON 唯一键、结构、6 个 UR 关节名、单调时间、起止静止；若加速（仅在 `ALLOW_RETIMING=True` 时允许）执行与 MoveIt 一致的 Bernstein 连续速度/加速度界限检查。
   - 输出 JSON 报告，`status="offline_checks_passed"`、`motion_sent=False`，供本机打包自检和工作站离线核对。

2. **`check --trajectory <file> --robot-ip <ip> --out <dir> [--auto-start / --no-auto-start] [选项]`**
   - 只读连接检查：**仅实例化 `rtde_receive.RTDEReceiveInterface(robot_ip)`，严禁实例化 `RTDEControlInterface`**，从接口层面杜绝意外发指令。
   - 逻辑与 ROS MoveIt 版 `check` 保持一致：
     - 校验 RTDE 连接有效且时间戳递增（新鲜度不超过 `state_timeout_s`，默认 `1.0 s`）；
     - 校验机器人模式 `getRobotMode() == 7`（`RUNNING`）且安全模式 `getSafetyMode() == 1`（`NORMAL`，排除急停、保护停、违例或故障）；
     - 校验所有关节静止（`max(|dq|) <= stopped_rad_s`，默认 `0.01 rad/s`）；
     - 若当前关节角在首点容差内（`max(|q - q[0]|) <= start_tolerance_rad`，默认 `0.01 rad`）且持续 `settle_s`（默认 `0.2 s`），返回 `status="read_only_checked"`；
     - 若首点偏差超限且开启 `--auto-start`（默认开启，与 MoveIt 一致），在确认静止后返回 `status="alignment_required"`、`blockers=["joint_position_mismatch"]`、`alignment.status="required_not_planned"` 与 `start_joint_error_rad`；
     - 若首点偏差超限且传入 `--no-auto-start`，返回故障 `joint_position_mismatch`（退出码 `2`）。
   - 记录 `<out>/states.jsonl` 与 `<out>/run_report.json`。

3. **`execute --trajectory <file> --robot-ip <ip> --out <dir> [--keyboard] [--auto-start / --no-auto-start] [选项]`**
   - 完整状态机与 ROS MoveIt 版 `moveit_operation` 逐阶段对齐：`preflight` →（可选 `waiting_start` 键盘待命）→ `after_start` 复核 →（若首点有偏差且 `--auto-start`）`alignment` 自动就位并确认停稳 → `main` 主轨迹跟踪并确认停稳 → 异常/按空格时 `confirm_stop`。
   - **发送前预检（`preflight`）**：校验文件字节未变更；实例化 `RTDEReceiveInterface` 与 `RTDEControlInterface(robot_ip)`；验证二者均 `isConnected()`、机器人模式 `RUNNING`、安全模式 `NORMAL`、持续 `settle_s` 静止（`--no-auto-start` 时同时要求已在首点容差内）。打印首点最大关节误差及是否需要就位。
   - **人工键盘门禁（`--keyboard`）**：
     - 复用 `standalone_keyboard.py` 的 `KeyboardControl`：预检通过后进入 `waiting_start`，持续监测机器人仍静止且未漂离 `observed_start`；按 `S` 后再次核对文件字节未变、状态正常且无停止请求才进入运动；运动前后任意时刻按 `Space` 立即中止（运动前记 `cancelled_before_start`，运动中停机后记 `operator_stopped`，不可代替实体急停）。
   - **自动就位阶段（`alignment`，与 `--auto-start` / `--no-auto-start` 对齐）**：
     - 当首点最大关节误差超过 `start_tolerance_rad` 且 `--auto-start` 开启时，执行从 `observed_start` 到 `curve.q[0]` 的低速平滑关节空间就位（使用五次起止零速零加速度样条 + 与主轨迹相同的 `servoJ` 闭环监控，受 `--alignment-joint-speed-rad-s` / `--alignment-joint-accel-rad-s2` 保守限速，默认 `0.1 rad/s`、`0.1 rad/s²`）；到达首点后必须确认静止持续 `settle_s` 且误差 `<= start_tolerance_rad`，才允许进入 `main` 阶段。
     - **与 ROS MoveIt 的差异声明**：脱离 MoveIt 后无工作站场景与笛卡尔碰撞规划服务，因此 `ur_rtde` 的自动就位是无环境避碰检查的关节空间低速移动，报告中如实记录 `collision_check_requested=False`、`mode="joint_quintic_no_collision_check"`；包内 `README.md` 与 MoveIt 版保持一致，仍默认推荐使用 `--no-auto-start`。
   - **主轨迹实时 `servoJ` 闭环跟踪（`main`）**：
     - 启动前最后一次核对文件字节未变、仍静止在 `curve.q[0]`、未收到停止信号。
     - 复用 `trajectory_contract.quintic` / `evaluate`，以固定控制周期 `dt`（默认 `0.002 s`，对应 UR e-Series 500 Hz；可通过 `--control-dt-s` 调整，如 125 Hz 时设 `0.008`）按实际经过时间采样五次 Hermite 样条 `q_cmd(t)`，忠实复现已验证的轨迹曲线和时序。
     - 每周期执行：
       1. 检查键盘停止信号及 `KeyboardInterrupt`；
       2. 读取实时状态，检查 `rtde_receive.isConnected()`、`rtde_control.isConnected()`、时间戳推进、机器人模式仍为 `RUNNING`、安全模式仍为 `NORMAL`；
       3. 检查实时跟踪误差 `max(|q_actual - q_cmd_prev|) <= max_tracking_error_rad`（默认 `0.05 rad`，约 `2.86°`），超限立即中断并锁存故障；
       4. 调用 `t_start = rtde_control.initPeriod()`、`rtde_control.servoJ(q_cmd, 0.0, 0.0, dt, lookahead_time, gain)`（默认 `lookahead_time=0.1 s`、`gain=300.0`，范围按 UR 文档约束在 `[0.03, 0.2]` 与 `[100, 2000]`）、`rtde_control.waitPeriod(t_start)`；
       5. 降采样记录状态日志到 `states.jsonl`（默认按 `poll_s=0.02 s` 记录，异常及阶段边界必写，避免 500 Hz 写盘阻塞实时循环）。
     - **正常结束收尾**：曲线结束后调用 `servoStop(stop_decel_rad_s2)`（默认 `2.0 rad/s²`），在 `stop_timeout_s`（默认 `5.0 s`）内等待 `settle_s` 确认新时间戳下静止且终点误差 `max(|q_actual - q[-1]|) <= start_tolerance_rad`，随后标记 `status="completed"`。
     - **异常/急停收尾（`finally`）**：一旦发起过运动且未正常完成，强制调用 `servoStop(stop_decel_rad_s2)` 与 `stopScript()`，轮询 `RTDEReceiveInterface` 确认新时间戳下速度持续 `settle_s` 低于 `stopped_rad_s`；若停机未确认则标记 `status="fault_latched"`、`stop_fault="stop_not_confirmed"`。最后调用 `disconnect()` 释放连接并写入 `run_report.json`（字段结构与 MoveIt 版保持一致）。

### 3. 静态打包与 `pipeline/real_robot` 集成

- **`control/hardware/standalone_pack.py`**：
  - `build_standalone_script(..., backend='ur_rtde', allow_retiming=False)` 拼接模块：
    - `trajectory_contract.py`（仅选取 `UR_JOINTS`, `write_json`, `unique_json_object`, `quintic`, `bernstein_bounds`, `evaluate`）
    - `standalone_plain.py`（仅选取共享的明文点表与五次样条类）
    - `standalone_keyboard.py`
    - `ur_rtde_runtime.py`
  - AST 静态导入检查：对 `backend='ur_rtde'` 额外禁止所有 ROS/MoveIt 包（`rospy`, `actionlib`, `moveit_commander`, `moveit_msgs`, `sensor_msgs`, `trajectory_msgs`, `geometry_msgs`, `std_msgs`），以及全部仓库内部包和仿真/重依赖库（`control`, `planning`, `perception`, `pipeline`, `mujoco`, `toppra`, `open3d`, `scipy`）。
  - `pack_standalone(..., backend='ur_rtde', format='plain')`：与 `backend='moveit'` 共用同一 `standalone_source_gate`，写出 `trajectory.json` 和 `ur7e_ur_rtde_trajectory_executor.py`。
- **`pipeline/real_robot/delivery.py`**：
  - 对每个 standoff（0/1/2/3 mm）在 `pack_one` 中同时校验并产出：
    - `ur7e_saved_trajectory_executor.py`（MoveIt 版，原有行为不变）
    - `ur7e_ur_rtde_trajectory_executor.py`（`ur_rtde` 版，四档脚本 SHA256 必须完全一致，根目录仅保留一份）
  - 逐档使用隔离 Python 子进程分别执行两个脚本的 `inspect --trajectory standoff_<n>mm/trajectory.json`，校验返回值、点数、时长与 `motion_sent=False`。
  - 交付包结构变为：
    ```text
    robot_package/ (或 offline_unverified/)
    ├── ur7e_saved_trajectory_executor.py        # ROS 1 + MoveIt 执行器（保留）
    ├── ur7e_ur_rtde_trajectory_executor.py      # 无 ROS 的 ur_rtde 执行器（新增）
    ├── standoff_0mm/trajectory.json
    ├── standoff_1mm/trajectory.json
    ├── standoff_2mm/trajectory.json
    ├── standoff_3mm/trajectory.json
    ├── delivery_manifest.json
    └── README.md
    ```
  - `delivery_manifest.json` 保留原 `script` 字段（指向 MoveIt 脚本）以兼容既有消费者，同时新增 `ur_rtde_script` 字段记录 `ur7e_ur_rtde_trajectory_executor.py` 的路径、字节数与 SHA256。

## 选择依据

- **为何选择 `servoJ` + 五次 Hermite 实时求值而非 `moveJ(path)`**：
  - 规划与导出阶段已完成基于五次 Hermite 样条的碰撞、姿态与动力学审计；`moveJ(path)` 依赖 UR 控制器内部 blend 半径与速度规划，会改写已验证的密集轨迹（10 ms 点间距）且难以保证实时停机和精确速度轮廓。
  - `servoJ` 逐周期下发同一五次样条求值点，忠实复现已验证的关节位置/时序，并支持 500 Hz 级跟踪误差与安全状态监测。
- **为何保留 `--auto-start` / `--no-auto-start` 以对齐 ROS 控制逻辑**：
  - 与现有 ROS/MoveIt 脚本（`moveit_runtime.py`）保持一致的 CLI 习惯、状态机（`check` 返回 `alignment_required`、`execute` 先就位停稳再走主轨迹）和报告结构，降低现场切换成本。
  - 同时明确标注差异：无 MoveIt 场景时自动就位仅做低速关节空间五次样条移动，不含环境避碰检查；包内 `README.md` 与 ROS 版一致，默认给出 `--no-auto-start` 的保守启动示例。
- **为何与 MoveIt 脚本并存而非替换**：
  - 保持既有 ROS 1 + MoveIt 工作站流程零破坏，用户可根据现场环境自由选用其中一种执行器，共用完全相同的 4 份 `trajectory.json`。

## 兼容性与风险

- **向后兼容性**：
  - 现有 `standalone-pack` 默认参数（`backend='protected'`、`format='portable'`）、`backend='moveit'`、`pipeline.real_robot` 的 CLI 参数及 `delivery_manifest.json` 原有字段均保持兼容。
  - `tests/test_real_robot_pipeline.py` 中原断言 `len(list(folder.rglob('*.py'))) == 1` 需同步更新为 `2`（分别对应 MoveIt 与 `ur_rtde` 执行器）。
- **主要风险与缓解**：
  1. **实时性/抖动风险**：Python 侧 500 Hz 循环若在非实时系统或高 I/O 下发生周期抖动，可能引起 `servoJ` 轻微卡顿。缓解：使用 `rtde_control.initPeriod()` / `waitPeriod()` 节拍同步，状态写盘降采样至 `0.02 s`，并提供 `--control-dt-s`、`--lookahead-time`、`--gain` 可调参数；超过允许跟踪误差立即停机。
  2. **无真实 UR7e 硬件验证**：本次开发与回归仅能在离线和 Mock 环境下验证逻辑，无法替代真机或 URSim 实测。交付文档、`run_report.json` 与 `delivery_manifest.json` 均如实标注 `hardware_validated=False` / `hardware_execution_ready=False`，要求现场先做 `inspect`、只读 `check` 及空载低速试运行验证。
  3. **跨平台键盘控制**：`standalone_keyboard.py` 基于 Linux POSIX `termios`/`select`。若目标控机为 Windows，当前 `--keyboard` 会明确报错拒绝；如需支持 Windows 控机键盘启停，可在审核时决定是否扩展跨平台适配。
  4. **轨迹安全边界**：独立脚本与 MoveIt 版一样为通用执行器，不自行核实原始感知/标定来源，也不提供恒力控制；须按 `delivery_manifest.json` 核验 SHA256 与现场授权。

## 实施步骤

1. **提取共享明文轨迹类**：在 `control/hardware/standalone_plain.py` 提取明文轨迹解析、五次样条求值、重采样、重计时及 Bernstein 速度/加速度审计类，更新 `control/hardware/moveit_runtime.py` 复用并确认原 MoveIt 回归全通过。
2. **实现 `ur_rtde` 运行时**：新增 `control/hardware/ur_rtde_runtime.py`，实现 `UR_JOINTS` 顺序校验与重排、`UrRtdeBackend`（隔离 `rtde_receive` / `rtde_control`）、`inspect` / `check` / `execute`、`servoJ` 闭环跟踪、实时故障监测、停机确认与 CLI。
3. **接入静态打包与 CLI**：更新 `control/hardware/standalone_pack.py` 与 `control/hardware/__main__.py`，新增 `backend='ur_rtde'` 支持和 AST 零 ROS 依赖校验。
4. **集成到 `pipeline/real_robot` 交付包**：更新 `pipeline/real_robot/delivery.py`，同步打包 `ur7e_ur_rtde_trajectory_executor.py`，增加独立 `inspect` 校验、manifest `ur_rtde_script` 记录及包内 `README.md` 说明。
5. **补充测试与文档**：新增 `tests/test_ur_rtde_hardware.py`，更新 `tests/test_real_robot_pipeline.py`、`pipeline/real_robot/README.md`、`control/hardware/ARCHITECTURE.md` 和 `control/hardware/README.md`。
6. **全面回归验证**：运行新增及已有回归套件并做 `git diff --check`。

## 验证与验收

- **新增单元测试（`tests/test_ur_rtde_hardware.py`）**：
  - 静态打包生成的 `ur7e_ur_rtde_trajectory_executor.py` 通过编译与 AST 检查，确认零 ROS/MoveIt 及零仓库内部导入；
  - 将生成脚本复制到仓库外独立目录，在不安装 ROS 与 `ur_rtde` 的隔离 Python 环境中运行 `inspect`，返回 `offline_checks_passed` 且 `motion_sent=False`；
  - `check` 使用 Mock 后端验证仅访问只读接口，绝不构造控制接口或下发运动；首点偏差、非静止、安全模式非 NORMAL、状态过期均正确拒绝；
  - `execute` 使用 Mock 后端验证：五次样条按 `dt` 完整下发 `servoJ` 直到终点并调用 `servoStop`、`joint_names` 乱序时正确映射为 `UR_JOINTS`、执行中文件篡改/跟踪误差超限/安全模式异常/断连/`Space` 按键均触发 `servoStop` + `stopScript` + `confirm_stop` 且准确记录状态；
  - `ALLOW_RETIMING=False` 时拒绝 `--speed-factor != 1` 与 `--sample-points`。
- **集成与回归命令**：
  ```powershell
  $py = ".\.venv\Scripts\python.exe"
  & $py -m unittest tests.test_ur_rtde_hardware tests.test_real_robot_pipeline tests.test_moveit_hardware tests.test_moveit_alignment tests.test_ros1_hardware tests.test_keyboard_hardware -q
  & $py -m unittest discover -s tests -t . -p 'test_*.py' -q
  & $py -m pipeline.run --params config/pipeline_outer_front.json --dry-run
  git diff --check
  ```
- **通过条件**：全部上述测试通过；使用示例 optical session 运行 `--offline-self-collision` 时可在新输出目录的 `offline_unverified/` 中生成两个脚本并均通过离线 `inspect`，且不会绕过默认模式的来源阻断。

## 回退方式

- 本次所有改动均集中在新增文件（`ur_rtde_runtime.py`、`test_ur_rtde_hardware.py`）与小范围扩展（`standalone_plain.py`、`moveit_runtime.py`、`standalone_pack.py`、`__main__.py`、`delivery.py`、`test_real_robot_pipeline.py` 及文档），不修改既有数据、配置或感知/规划模块。
- 失败时直接通过 Git 还原上述涉及文件并删除新增文件，即可完全恢复到变更前状态，保留已有输出与工作区其他开发者的修改。

## 审核记录

- 2026-12-17：开发者在本会话审阅修改清单与与 ROS 对齐的控制逻辑后回复“机器是windows，帮我修改一下”，明确批准按本方案实施并补充 Windows 控制台 `--keyboard` 支持。仅限离线与 Mock 验证，不授权真机运动或改变来源放行规则。
