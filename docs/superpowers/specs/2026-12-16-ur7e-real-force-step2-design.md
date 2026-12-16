# UR7e 真机力控迁移第 2 步：RTDE 传输、重力补偿与静态标定

- 状态：已批准，实施完成（离线验收）
- 日期：2026-12-16
- 基线：`wyh-real-force` 的 `c9b2a5b`（第 1 步经开发者验收后定向提交，9 个文件；未暂存 assets/contact）。

## 问题、目标和范围

新增可注入 mock 的底层运动传输、全姿态三维力补偿及人工摆姿标定入口，为后续闭环执行提供接口；本次开发和测试不连接或驱动真实设备。

新增 `control/real_force/ur_rtde_transport.py`、`gravity_comp.py`、`calibrate_gravity.py` 和 `tests/test_real_force_transport_gravity.py`；仅更新 real_force 的导出和 README。禁止修改 employment、任何旧 ur7e_saved_trajectory_executor、规划/导出、正式配置和依赖文件。保持标准库 + NumPy/SciPy；ur_rtde 仅在显式 connect 时延迟导入，mock/CLI --help 不需要安装它。

不改写第 1 步导纳及恢复策略，不重新实现 wyh 已验证的仿真算法；其等价迁移是已记录的独立后续工作。本步也不接入轨迹执行主循环或更改既有执行就绪门槛。

## 当前接口与选择依据

- `URRobotBackend.connect()` 实际委托 `transport.connect(self.host)`；因此新接口必须同时支持构造时 host 和 connect(host=None)。
- `HardwareState.tcp_pose_m` 在现有后端中是 4×4 齐次矩阵，不能悄悄改成 UR 的 6D 旋转向量。
- Kunwei 驱动仅发布原始设备单位和 monotonic 时间戳；示例脚本出现 Kg 标注，不能自动当 N。标定和补偿模型的输入统一为 N。
- 官方 ur_rtde 说明 servo 由 servoStop 停止，异步 move 可用 stopJ/stopL 中止。因此 move_j 采用异步下发，让停止调用有机会执行，不能用长时间阻塞的 moveJ 占住控制路径。
- API 依据（2026-12-16 查阅）：[官方 FAQ](https://sdurobotics.gitlab.io/ur_rtde/pages/core_concepts/faq.html)、[异步运动示例](https://sdurobotics.gitlab.io/ur_rtde/pages/examples/basic_motion/move_async_example.html)、[ServoL 示例](https://sdurobotics.gitlab.io/ur_rtde/pages/examples/high_frequency_servoing/servol_example.html)。实际机器人及安装库版本仍需现场核对；离线测试不构成现场验收。

## 设计一：URRTDETransport

构造接受 host、可选 control/receive 接口工厂和可选 SI 六轴 wrench provider；仅 connect 创建真实接口，连接失败清理已创建对象。禁止隐式重连、解除机器人保护或自动复位故障。

- read_state：返回扩展 HardwareState，保留 joint_position_rad / joint_velocity_rad_s / tcp_pose_m（4×4）/ time_s，额外提供 q、dq、tcp_pose（6D，位置 m、旋转向量 rad）、R_base_tcp。旋转向量通过 NumPy Rodrigues 转换，含零角度分支。接收机器人时间戳和本地读取时间，不宣称多个 getter 构成硬件原子快照。
- read_force：只读注入的六轴 N/N·m provider；未配置时明确报错，不把 UR 内置力或零向量冒充 Kunwei。read_state 未配 provider 时以 force_valid=false、wrench_N_m=NaN 明确表示无力数据，运动学状态仍可供标定读取。
- command_joint_position 对接 servo_j；command_joint_velocity 明确抛 NotImplementedError，本步不新增 speedJ 策略。这样保持 URRobotBackend 的委托方法可调用且失败明确，不修改旧 backend。
- move_j(q_target, speed=0.1, accel=0.2)：参数为 rad、rad/s、rad/s²，校验六个有限值和正速度/加速度，异步 moveJ 下发。返回只代表指令被接受；本步不自动等待到位或随后启动轨迹。
- servo_l / servo_j：保留所需默认 dt=0.008 s、lookahead_time=0.1 s、gain=300，校验六维有限值和 SDK 支持参数范围，显式映射 servoL/servoJ 参数。周期调度归后续执行循环负责，本步不宣称 Python 为硬实时系统。
- emergency_stop(reason)：先锁存软件故障，再尽力执行 servoStop 和 stopL；若当前为 moveJ，还调用对应 stopJ。单一停止调用失败仍尝试其余停止动作，记录错误，所有运动入口拒绝继续发点。不得让运动线程占用的长锁阻止停止请求；SDK 调用本身的阻塞/并发限制须如实报告。
- disconnect：先锁存禁止运动并执行上述停止序列，在有新状态时检查关节/TCP 速度，默认关节速度阈值 0.01 rad/s、TCP 线速度 0.001 m/s、连续稳定 0.2 s，最多等待 5 s；随后尽力停止脚本、断开两个接口。停止失败或无法确认停稳时，清理连接并明确抛出/保留 stop_unconfirmed，不报告安全停稳。
- reset_emergency_stop：仅在连接有效、停止动作无未解决错误且新反馈确认停稳后允许显式软件复位；重新 connect 不能清除锁存。复位不解锁机器人安全系统。

## 设计二：GravityCompensator

定义 `R_A_B` 将 B 系向量旋转到 A 系。`R_flange_sensor` 为 sensor→flange，`R_base_sensor` 为 sensor→robot base；位置 m 不参与此三维力模型。模型为：

`F_raw_sensor[N] = force_bias_sensor + R_base_sensor.T @ g_world + F_external_sensor`。

这里 g_world 是**基座坐标中的负载重力力向量（N）**，为兼容需求保留该名字，不是 m/s² 加速度；不另假定 planning_world 与 base 重合。

- fit_from_samples：至少 6 个有限静态姿态样本，旋转须为 SO(3)。将各 `[I, R.T]` 和 F 堆叠，最小二乘求 6 个未知数 bias/g；检查秩为 6、条件数不超过 1e6，拒绝相同姿态或近退化数据；相同/重复姿态不计为满足 6 个不同姿态。返回逐姿态残差及 RMS，拟合成功后更新参数并重置滤波状态。
- mass_kg = norm(g_world) / 9.80665。只提供 mass_kg 时采用 base -Z 的标准重力方向；若基座倾斜应提供方向或直接使用拟合向量。JSON 同时提供质量和向量时检查一致性。
- compensate(raw_force_sensor, R_base_sensor, dt=None)：先减 bias 和当前重力投影，再左乘 R_base_sensor 输出 F_ext_base[N]。默认不滤波、无死区，非有限输入或非法旋转立即报错，不将异常吞成零力。
- 可选一阶/二阶低通：一个或两个串联的一阶极点，alpha=1-exp(-2*pi*cutoff_hz*dt)，二阶明确为串联结构，不称为 Butterworth。启用时 dt 必填且为正有限值；reset_filter 后首样本初始化为当前补偿力，避免历史姿态污染。
- 可选径向死区：norm(F)<=deadband_N 时输出零，否则输出 F*(1-deadband_N/norm(F))，保持方向和边界连续。处理顺序为补偿→旋转→滤波→死区。
- JSON 保存 schema、单位、frame=robot_base、bias、g_world、mass、R_flange_sensor 和滤波配置；原子写入、默认拒绝覆盖已有文件。加载时校验矩阵、形状、有限值和单位。只补偿三维力，不宣称已经完成力矩/重心标定。

## 设计三：人工摆姿标定 CLI

入口 `python -m control.real_force.calibrate_gravity --robot-ip ... --sensor-ip 192.168.50.25:5152 --out outputs/<new-run>/gravity_calib.json`，支持 6–8 姿态，默认 8。仅显式运行采集命令才连接传感器与 RTDEReceive；--help 完全离线。本步使用示教器进入/退出自由拖动，不从 CLI 自动开启 freedrive 或下发运动。

额外显式输入：`--force-scale-to-n`（从设备单位到 N 的已标定系数）、`--mount-rotation-json`（R_flange_sensor）和 `--tcp-in-flange-json`（已知 TCP 在法兰下的旋转）。不将缺失的安装旋转默认设为单位阵。由 `R_base_flange = R_base_tcp @ R_flange_tcp.T`，再乘 R_flange_sensor 得到 R_base_sensor。这样无需为只读标定构造 RTDEControl 或上传控制脚本。

操作者每次摆好后回车，采集 1 s **不同时间戳的新帧**；每帧年龄 <=30 ms，至少 20 个有效样本，同时记录接收机器人姿态/速度，避免高速重复读取同一帧伪装采样数。
静止条件：`Std_3D = sqrt(var(Fx)+var(Fy)+var(Fz)) < 0.05 N`（样本标准差，ddof=1）；并要求关节速度绝对值最大值 <0.01 rad/s、1 s 内姿态相对首样本偏转 <0.5°。断流、无效读数或未静止拒绝本姿态，允许重新采集；不自动保存无效标定。

每姿态保留静态均值和对应旋转（用静止窗口首个有效旋转，姿态波动由上述条件约束），打印拟合后残差 N；保存原始采样/姿态/尺度与拟合诊断到同次输出目录，标定 JSON 不改正式配置。Ctrl+C/异常关闭 sensor 和只读 receive，清理失败如实报告。该入口没有任何自动移动或力控执行。

## 实施步骤、兼容性与风险

1. 批准后先实现可注入传输和模式停止/故障锁存测试；保持现有 backend/state 契约。
2. 实现独立补偿模型、参数序列化、纯数学拟合与滤波测试。
3. CLI 只编排现有驱动、只读状态、静止采样和拟合；通过注入对象离线测试采集失败及退出清理。
4. 更新 README 的单位、坐标链、参数及入口；运行回归并记录实际结果。

风险：SDK 成功返回不证明实际停稳；错误安装旋转/单位会直接污染补偿；传输不实施碰撞检查或路径规划。原始 SI 合力可能包含负载重力，第 1 步 raw 3.5 N 护栏保持原义；本步不放宽它，也不将补偿后的低力当作原始力已安全。安装负载与阈值不兼容时须在后续控制接入方案中明确处理。

## 验证与验收

- `python -m unittest tests.test_real_force_transport_gravity -v`：mock 参数/读写、connect(host) 委托、4×4 与 6D 姿态一致、关节位置委托、未支持速度模式明确失败、急停后不再发点、显式复位、停止调用顺序、停止失败不伪报成功、连接失败清理。
- 固定随机种子生成 8 组三维随机旋转与已知 bias/g，逐姿态拟合和补偿误差 <1e-6 N；已知外力恢复、不同姿态、JSON 往返、秩亏/病态样本拒绝、旋转合法性、质量单位、径向死区、一阶/二阶阶跃响应和滤波复位。
- CLI mock 新帧采样、静止度、重复帧、安装旋转链、超时/中断清理、拟合残差；只 mock，不连接硬件。
- `python -m unittest tests.test_real_force_core tests.test_ros1_hardware -q` 回归第 1 步的 57 项测试；隔离子进程禁止 rtde_control/rtde_receive/mujoco/open3d/rospy 后导入/运行纯数学测试与 CLI --help。
- `git diff --check`，确认旧保护路径和 assets/contact 没有本次改动；缺依赖明确报告，不自动安装或扩大运行范围。

## 回退与审核记录

回退仅撤回本步新增文件和 real_force 导出/README 的定向修改，保留第 1 步提交、既有资产及所有采集数据；不执行全局 clean/reset。

审核记录：2026-12-16，本会话开发者明确回复“批准 `docs/superpowers/specs/2026-12-16-ur7e-real-force-step2-design.md` 第 2 步设计方案，请立即开始实施”，并授权全部离线单测通过后在 wyh-real-force 提交。批准范围为本方案的传输、补偿、标定 CLI、测试及接口文档；继续禁止修改旧代码和暂存 assets/contact。


## 实施与验证记录（2026-12-16）

- 新增方案列出的三个模块与 `tests/test_real_force_transport_gravity.py`；更新 real_force 的 `__init__.py` 和 README，未改写第 1 步导纳与恢复算法。
- 完整离线命令：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_ros1_hardware -q`，93 项全部通过（第 1 步 30、第 2 步 36、既有 ROS 契约 27）。
- 固定种子 8 姿态最小二乘：最大姿态残差 `4.46338653319893e-15 N`，RMS `3.347798787019178e-15 N`，满足 <1e-6 N。
- 覆盖停机顺序、持续新鲜反馈确认、停止失败清理、软件锁存与复位、运动/停止在途并发及复位期间新停止请求；无假定 SDK 成功即已停稳。
- CLI 覆盖坐标安装链、单位尺度、新帧采集、静止度/姿态漂移、重复/断流/非有限帧拒绝与重采、拟合保存、Ctrl+C 和清理失败；保存拒绝覆盖。
- 隔离子进程禁止导入 rtde_control、rtde_receive、mujoco、open3d、rospy 后，模块导入、8 姿态拟合及 CLI --help 通过；静态禁止依赖检查通过。
- Python 3.11 / NumPy 1.24.3；未安装或升级依赖，无真实 SDK/传感器通信、机器人运动或仿真验收。本次“完整离线”指上述第 1、2 步及相关契约回归，不代表整个项目依赖 MuJoCo 的仿真测试已运行。
- `git diff --check` 与定向暂存检查在提交前执行；保护路径无差异，资产不在本次提交范围。无设计范围扩大；SDK 内部阻塞仍可能超出客户端轮询期限，现场实时性及停止性能尚待实机验收。
