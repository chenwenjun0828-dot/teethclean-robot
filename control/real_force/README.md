# UR7e 力控组件与执行入口

数学与编排依赖标准库、NumPy/SciPy，不导入 MuJoCo、Open3D 或 ROS；真实连接在显式运行硬件入口时延迟导入 ur_rtde。
批准方案及验证记录见 [第 1 步设计](../../docs/superpowers/specs/2026-12-15-ur7e-real-force-step1-design.md)。

## 导纳

```python
from control.real_force import RealAdmittanceCore

core = RealAdmittanceCore()
core.engage_bumpless(normal_force_N=1.0, offset_m=0.0)
result = core.step(normal_force_N=1.2, tangent_force_N=0.1, dt=0.002)
```

法向力沿牙面外法向带符号，切向力为非负幅值，均为 N；`offset_m` 正值向外退让。
`engage_bumpless` 保持所传当前位置与速度，初始化滤波/目标为当前法向力，再用 0.4 s
五次 smoothstep 过渡到名义 1 N。`reset()` 从零偏移和速度开始，不能代替连续切换。
`step` 要求有限输入和 `0 < dt <= 0.02 s`，异常输入抛出 ValueError 且不更新状态。

`AdmittanceConfig` 集中管理参数。质量 5 kg、阻尼 300 N·s/m、滤波 5 ms，
速度不超过 2 mm/s、加速度 0.05 m/s²、偏移默认不超过 ±3 mm；碰到偏移界时速度归零。
真机入口可在已审核 execution-config 中用可选字段 `max_displacement_m` 覆盖该行程上限；缺省仍为 0.003 m。CLI 不提供该参数。
本核心不维护虚拟时钟：调用方按 `t += result['feed_scale'] * dt` 推进名义轨迹。

切向力 0.5–1.5 N 和合力 1.8–2.5 N 分别降速，取较小缩放。
切向力达到 1.5 N 持续 0.2 s，或合力达到 2.5 N，进入 `SOFT_UNLOAD` 并暂停进给，
将目标平滑降到 0.4 N。低切向力（<0.5 N）和低合力（<2 N）稳定 0.2 s，
且卸载渐变已完成后，平滑恢复目标和进给；再次遇阻中断恢复。恢复完成返回 `NORMAL`。
这些新增切向力阈值是经方案批准的离线候选值，尚无真机整定结果。

## 传感器与安全护栏

`from control.hardware import KunweiForceSensor`。构造不联网；只有显式 `start()` 连接
默认 `192.168.50.25:5152`。`stop()` 关闭连接和接收线程，可重复调用。
默认 `mode='stream'` 发送 `48 AA 0D 0A` 连续流，读超时保持 100 ms。`mode='query'` 先发送停止命令并清空
缓冲，做两次 `49 AA 0D 0A` 预热；之后每隔 8 ms 发送一次询问、不等上一帧回复。预热仍用构造时的读超时，
进入运行循环后读超时改为 10 ms。现场只读探测确认 query 回包帧头为 `49 AA`、帧尾为 `0D 0A`。
运行循环按该帧头同步；超时、半帧或错帧时丢弃残包并立刻再发一次 `0x49`，采集线程继续运行。
现有调用方不传 `mode` 时行为不变。
已启动时再次 start 抛出 RuntimeError；断流不自动重连，必须 stop 后重新 start。
连接时保持 `TCP_NODELAY`；Linux 下每次成功 `recv` 后重设 `TCP_QUICKACK=1`。

`get_latest_sample()` 返回 None 或
`{'wrench': numpy_array_of_six_channels, 'timestamp_monotonic_s': float}`；
`get_latest_force()` 返回六轴数组副本或 None。`last_error` 提供接收/连接异常，`running`
报告线程状态。`timeout_requery_count` 和 `resync_count` 分别累计 query 运行期超时重查次数和重同步次数。
断开不刷新旧时间戳，stop/restart 清空旧样本。
stream 帧头为 `48 AA`，query 帧头为 `49 AA`；两者都是 24 字节 `<ffffff` 载荷和 `0D 0A` 帧尾，无独立 CRC。
非有限载荷会如实发布，供护栏急停，不能静默回退到旧的有限力值。

驱动只提供传感器原始单位/轴向。所提供参考脚本的示例标注了 Kg；本步不据此推定换算系数。
在进入核心及护栏之前，调用方必须完成经过标定的 N/N·m 转换和所需补偿/坐标变换。
原始 wrench 指转换为 SI 后、尚未补偿的六轴值；补偿后 wrench 也必须为 SI。

```python
from control.real_force import SafetyGuard

guard = SafetyGuard()  # 3.5 N, 0.3 mm/step, 30 ms
decision = guard.check_and_limit(
    raw_wrench=[0, 0, 1, 0, 0, 0],
    compensated_wrench=[0, 0, 1, 0, 0, 0],
    sample_age_s=0.002,  # time.monotonic() - sample['timestamp_monotonic_s']
    previous_offset_m=0.0, requested_offset_m=0.001,
    previous_position_m=[0, 0, 0], requested_position_m=[0, 0, 0.001],
)
assert decision['send_allowed']
assert decision['limited']
```

每次下发前必须调用 `check_and_limit`。previous 参数必须是上一条**实际发送**的指令。
对法向增量与最终三维位移范数采用同一缩放系数，保持请求增量之间的比例。
不能把分别限幅后的法向偏移再次叠加到已经受限的 position，否则会重复计算。
原始/补偿后任一合力 >3.5 N，年龄 >30 ms、负年龄、缺样本、非法形状或 NaN/Inf
均锁存 `E_STOP`，返回 `send_allowed=False`，调用方不得发送；需由后续执行层落实停止。
力矩只检查有限性，不与力一起求范数；等于阈值时仍允许。
reset 仅用于新实验的显式初始化，不能在运行循环中自动清除故障。

## 轨迹采样

```python
from control.real_force import TrajectoryLoader

# 文件或含 trajectory.json 的目录；不依据 standoff_*mm 文件夹名追加偏移。
trajectory = TrajectoryLoader('path/to/standoff_2mm', z_offset_m=0.02)
segment = trajectory.slice(1.0, 3.0)
nominal = segment.sample(0.5, interpolation='quintic')
```

支持 ros_export 完整 JSON 和只有 joint_names/points 的精简交付格式。
关节为 rad，时间为 s，TCP 为 `[x,y,z,qx,qy,qz,qw]`，平移 m。
完整导出要求其原有 SI units 与 `planning_world` 参考系声明；不转换坐标系。
精简格式缺 TCP 时仍可采样关节，返回 `tcp_pose=None`；非零 z_offset_m 明确抛出 ValueError。
精简格式若提供 TCP，调用方须自行确认参考系，采样器不会假定它等于 UR base。

线性模式插值关节及 TCP 平移；五次模式复用现有权威 quintic/evaluate 的 q/dq/ddq
插值，无导数时使用零端点导数五次 smoothstep。TCP 五次平移与旋转进度使用 smoothstep，
旋转按最短弧四元数插值；不会从关节插值推导 FK。
两种模式的 TCP 都是名义参考，不保证与插值关节角运动学一致。
只提供 velocity 或 acceleration 其中一项、部分点缺字段、非有限数据、重复/逆序时间、
非单位四元数或越界采样均拒绝。

slice 使用相对当前子段的闭区间 `[start_s, end_s]`，保留原始曲线，局部时间归零；
`times` 返回边界与内部节点的副本，`source_time_s` 和 `source_start_s` 可追溯原始时间。
全局 +Z 抬升只改名义 TCP 位置，不改 q/姿态；完整导出的 +Z 是 planning_world +Z。
该偏移尚未经过 IK、碰撞或运动学重验，不能据此驱动机器人。

## 离线验证

从仓库根目录运行：

```bash
python -m unittest tests.test_real_force_core -v
```

测试数据使用系统临时目录，TCP 使用 mock socket；禁止依赖的导入/采样检查在隔离子进程中执行。
这些测试不替代硬件标定、补偿、实时性、独立看门狗或真实停止响应验证。

## 第 2 步：RTDE 传输与全姿态重力补偿

实现依据：[第 2 步批准方案](../../docs/superpowers/specs/2026-12-16-ur7e-real-force-step2-design.md)。
本步保持第 1 步导纳策略不变，尚未完成与 wyh 仿真控制器的等价迁移。

`URRTDETransport(host, control_factory=..., receive_factory=...)` 在显式 connect 时
构造 SDK 接口；未注入工厂时才导入 rtde_control/rtde_receive。构造、普通导入、单测和 CLI
--help 不需要 ur_rtde。connect(host) 也兼容 URRobotBackend 的委托调用。

read_state 返回 RTDEState（HardwareState 子类）：q/dq 单位 rad、rad/s；tcp_pose 是
UR 的 `[x,y,z,rx,ry,rz]`（m/旋转向量 rad），R_base_tcp 为 TCP→base 的旋转矩阵；
继承的 tcp_pose_m 保持 4×4 齐次矩阵。time_s 为机器人时间，received_monotonic_s 为本地
读取时间；多个 SDK getter 并非硬件原子快照。无 SI 六轴 wrench_provider 时，force_valid
为 false、wrench_N_m 为 NaN，read_force 明确报错，不返回虚构零力。

运动入口：move_j(q, speed=.1, accel=.2) 是异步 moveJ，返回成功只表示接受请求；
servo_l/servo_j 默认周期 .008 s、lookahead .1 s、gain 300。实际循环调度、到位确认、
路径与力保护由后续执行层负责。command_joint_position 对接 servo_j；速度模式明确未实现。

emergency_stop 首先锁存软件故障，尝试 servoStop、stopL，moveJ 模式额外调用 stopJ；
并发在途指令返回后再次落实停止。后续运动被拒绝，停止请求不等待运动派发锁。
disconnect 先停止，检查持续更新的关节速度 <.01 rad/s、TCP 线速度 <.001 m/s，稳定 .2 s，
最多等待 5 s，再 stopScript、断开控制/接收接口。若 `servoStop` 已接受且 RTDE 读到
`max(|dq|) < 0.01 rad/s`，控制器拒绝冗余的 `stopL`/`stopScript` 只记信息日志，不升格为
`stop_unconfirmed`。读不到静止状态或 `dq` 未归零时，这类拒绝仍报 `stop_unconfirmed`。
其他失败仍尝试所有清理，抛 stop_unconfirmed。
成功 disconnect 也保留软件停止锁存；重新连接不会自动允许运动。
reset_emergency_stop 必须显式调用，有未解决停止错误、无新鲜停稳反馈或确认中出现新停止
请求时拒绝复位。SDK 内部调用可能阻塞，以上超时无法中断一个卡在 SDK 内部的调用；
不承诺硬实时响应，也不代替实体急停或现场停止距离测试。

### 补偿模型

```python
from control.real_force import GravityCompensator

comp = GravityCompensator(R_flange_sensor=known_mount_rotation)
fit = comp.fit_from_samples(rotations_base_sensor, raw_forces_sensor_N)
comp.save('outputs/new_calibration/gravity_calib.json')
restored = GravityCompensator.load('outputs/new_calibration/gravity_calib.json')
external_force_base_N = restored.compensate(raw_force_sensor_N, R_base_sensor)
```

所有输入力必须已经转换为 N。模型为 `F_raw = bias + R_base_sensor.T @ g_world + F_ext_sensor`。
g_world 是机器人 base 系中的负载重力**力向量 N**；质量为其范数 / 9.80665，不能将它
当作加速度或 planning_world 向量。仅指定 mass_kg 时假定重力沿 base -Z；倾斜基座应拟合或
显式提供 g_world。R_A_B 表示 B→A，R_flange_sensor 是固定 sensor→flange 安装旋转。
fit 要求至少 6 个不同姿态，检查秩与条件数，返回逐姿态残差和 RMS；不会标定力矩或重心。

默认不滤波、无死区。filter_order=1/2 启用一个或两个串联一阶低通极点，cutoff_hz 默认 10，
此时 compensate 必须传正 dt（秒）；滤波在 base 系进行。reset_filter 后首帧按当前补偿力
初始化，避免零初值的瞬态。deadband_N 采用径向连续死区：区内为零，区外扣除相同幅值并保持
方向。顺序是补偿→旋转→滤波→死区；数据异常报错，不转换成零力。JSON 校验单位与矩阵，
原子创建，拒绝覆盖；同目录硬链接发布若文件系统不支持会明确失败。

### 示教器人工摆姿标定

先通过示教器人工摆姿，停稳后按回车；程序不启用 freedrive、不上传控制脚本、不下发运动。
准备两个 JSON 文件，内容分别是已确认的 3×3 R_flange_sensor 与 R_flange_tcp 数组，
例如 `[[...],[...],[...]]`。不得为了运行而假填单位阵。

```bash
python -m control.real_force.calibrate_gravity --help
python -m control.real_force.calibrate_gravity \
  --robot-ip ROBOT_IP --sensor-ip 192.168.50.25:5152 \
  --force-scale-to-n CONFIRMED_SCALE \
  --sensor-mode stream \
  --mount-rotation-json MOUNT_ROTATION.json \
  --tcp-in-flange-json TCP_ROTATION.json \
  --poses 8 --out outputs/new_calibration/gravity_calib.json
```

CONFIRMED_SCALE 是经过确认的设备单位→N 的正系数；若原始输出已是 N，填 1。
`--sensor-mode` 默认 `stream`。已确认单位为 N 的正式标定使用 `--force-scale-to-n 1` 与 `--sensor-mode query`。
参考脚本写有 Kg，无法据此确定实际设备单位。本步不自动猜测或修改传感器单位配置。
R_base_sensor = R_base_tcp @ R_flange_tcp.T @ R_flange_sensor；不直接把 TCP 姿态当传感器姿态。

默认采集 8 姿态，可选 6/7/8；每姿态 1 s，至少 20 个不同时间戳的新帧，覆盖该窗口，
帧龄不超过 30 ms。Std_3D 是各轴样本标准差（ddof=1）的范数，必须 <.05 N；关节速度
须 <.01 rad/s，姿态漂移 <.5°。无效窗口拒绝并允许重采，Ctrl+C 清理两个连接。
采集成功保存标定和同目录 `gravity_calib.samples.json`，后者含设备原始帧、转换尺度、
姿态、速度及拟合诊断。两文件分别原子发布，后一步失败可能保留诊断，程序会报错；不覆盖已有输出。
运行时应选择 outputs 下的新目录，CLI 缺省文件名 gravity_calib.json 仅为参数兼容，不建议在源码根目录采集。

离线完整测试命令：

```bash
python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_ros1_hardware -v
```

本步的标定 CLI 用 RTDEReceive 只读采集。传输层的 move/servo 方法仍须由后续执行层接入
SafetyGuard；此处没有完整真机力控循环。原始 SI 力可能包含负载重力，本步不调整 raw 3.5 N
保护阈值。SDK 版本、现场单位和安装旋转、设备停止性能均尚无本步真机验收结果。

## 第 3 步：主循环、空中试手与闭环日志

批准方案：[第 3 步设计](../../docs/superpowers/specs/2026-12-16-ur7e-real-force-step3-design.md)。
入口为 `python -m control.real_force.run_real_force`；目标调度率 125 Hz，默认 speed-scale=.25。
本次验收使用注入的响应式 mock；未连接真实机器人，不能据此宣称硬实时、避碰或贴牙力控验收。

```bash
python -m control.real_force.run_real_force --help
# 只有完成坐标/工具/单位/轨迹与进场路径核验后，才在现场使用此入口：
python -m control.real_force.run_real_force \
  --robot-ip ROBOT_IP --sensor-ip 192.168.50.25 --sensor-port 5152 \
  --sensor-mode query --deadband-n 0.10 \
  --trajectory APPROVED_TRAJECTORY.json --gravity-calib GRAVITY_CALIB.json \
  --execution-config REVIEWED_EXECUTION.json \
  --out outputs/new_air_run --rate-hz 125 --target-force-n 0 \
  --emergency-force-n 3.5 --air-lift-m 0.02 \
  --t-start 1.0 --t-end 3.0 --speed-scale 0.25 --keyboard --auto-start
```

`--sensor-mode` 默认 `stream`；现场已验证的坤维采集使用 `query`。`--deadband-n` 只覆盖本次运行的补偿死区，不改写标定文件；未给出时沿用标定文件中的 `deadband_N`。硬急停仍检查未滤波、无死区补偿力。导纳阻尼保持 `300 N·s/m`。

路径、截段时间和 IP 为现场输入；out 必须不存在，运行不会覆盖旧日志。
`--keyboard` 复用既有 KeyboardControl：预检后按 S 开始，Space/EOF/监听异常停止且不续跑。
`--auto-start` 必须与 `--keyboard` 同时使用；预检 0.5 s 通过后不再等待 S，直接对齐并进入伺服，空格仍可随时停机。
进入伺服时打印一次 `>>> SERVO RUNNING: 可轻推手柄，按空格停止 <<<`。
独立后台线程每 150 ms 用 `\r` 刷新阶段、虚拟时间、补偿力/力矩、法向力和原始合力；伺服循环不在该路径同步打印。
退出前显示线程补一个换行，避免 JSON 摘要粘在刷新行后面。
等待 S、查询与异步 moveJ 对齐期间也检查停止事件和力反馈。无 --keyboard 时预检通过后直接对齐。
键盘沿用原监听器，输入轮询与 SDK 内部阻塞可能带来延迟，不能将 Space 当作实体急停。

### 执行配置

以下为**字段结构说明**，省略的数值/证据必须来自现场确认，不能照填单位阵或假审核字符串：

| 字段 | 契约 |
| --- | --- |
| trajectory_sha256 / gravity_calib_sha256 | 所选两个文件原始字节的 SHA256 |
| mode | air（目标 0）或 contact（正目标，如 .8/1.0 N） |
| reviewed_by / coordinate_evidence / tcp_evidence / entry_path_evidence | 负责人及对应现场证据定位 |
| T_base_planning_world | 4×4 planning_world→robot base 变换，平移 m |
| R_flange_tcp | 3×3 TCP→flange 固定旋转 |
| active_tcp_offset | `[x,y,z,rx,ry,rz]`，m/rad，须与控制器 active TCP 一致 |
| force_scale_to_n / torque_scale_to_nm | 设备原始单位→N / N·m，各自独立的正系数 |
| max_entry_distance_m | 已审核进场路径允许的最大平移距离；同时检查实际累计进场位移 |
| max_displacement_m | 可选，导纳法向行程上限，单位 m；缺省 0.003。须为正有限值 |
| normal_base | AIR 模式中显式给出的 base 系外法向单位向量 |
| lift_direction_base | air-lift-m>0 时必填，base 系经确认的安全抬升方向单位向量 |
| normal_reference | contact 模式用：source_evidence、frame=planning_world、原轨迹 times_s 和单位 vectors |

contact 法向按源时间插值并归一化；需覆盖截段，连续节点夹角不超过 15°，不接受法向翻转，
不从工具轴或网格重新生成法向。world→base 变换、全局抬升和法向偏移各施加一次。
`synthetic_test_data=true` 仅供 Python 注入 mock 的离线测试；CLI 永远不接受它作为真实运动授权。

轨迹必须有 TCP、明确的 `tcp_reference_frame=planning_world`，以及 source 中明确的
execution_ready=true、robot_execution_allowed=true、simulation_only=false。
任意已知 source/root 的 geometry_only、simulation_only=true、禁止执行字段都会导致拒绝；
外部配置不能覆盖源禁令。当前 employment 的精简关节 JSON 不能直接用于这个入口。
负责人/证据字段存在不代表独立碰撞、标定或现场安全验收已完成，来源报告仍须由现场核实。

标定坐标链为 `R_base_sensor = R_base_tcp @ R_flange_tcp.T @ R_flange_sensor`。
力先转 SI 再补偿；raw 与**未滤波**补偿后任一合力超 3.5 N 都停止，低通和死区不掩盖冲击。
力矩通道验证有限性并按独立尺度换算，但没有重心/力矩补偿，日志不宣称六轴全补偿。
原始力含负载重力；如果负载本身已超 raw 阈值，启动会拒绝，不在本步豁免它。

### 模式和执行顺序

目标 0 使用 AIR 导纳：`M*x_ddot+B*x_dot+300*x=Fn`，质量 5 kg、阻尼 300 N·s/m，
仅空中模式有回位刚度。正外力沿指定法向退让，撤力后回位，不启用正接触目标或 .4 N 卸载目标。
目标 .8–1 N 保留第 1 步非零目标核心；尚未宣称它与 wyh 仿真算法等价，不改写原仿真策略。

启动前需 .5 s 新鲜、静止的无载数据，默认未滤波补偿残余合力 <=.2 N；首帧等待最多 3 s。
每个新帧才推进滤波状态。缺帧、倒退时间戳、NaN/Inf、力龄>30 ms、机器人时间戳断流都会停止。
等待 S 后重新预检；截段/抬升后的 TCP 先 IK 查询（源 q 作 qnear），分支差最大 .2 rad，
再用显式 active TCP 的 FK 核对位置 .5 mm、姿态 .5°；不自动更改 TCP。
异步 moveJ(speed=.1, accel=.2) 后，持续检查安全并确认 q/TCP 到位、关节停稳 .2 s，最长 30 s。
moveJ 轨迹是关节运动，不保证器械走直线，必须有单独现场进场路径审核。

伺服阶段把名义 TCP、抬升和法向偏移合成后再过护栏。最终每拍位置范数/法向增量限 .3 mm，
姿态增量 >.5° 则停止；四元数转轴角选择接近上次命令的等价分支。内部状态同步到已发送偏移，
限幅拍冻结名义时间；持续不推进超过 5 s 停止。正常按 `dt*speed_scale*feed_scale` 推进时间。
末端需实际下发并根据后续实际 TCP/q 反馈持续确认到位、停稳，接受请求本身不算完成。停稳要求位置误差 < 0.5 mm、姿态误差 < 0.5°、`dq < 0.01`，并用最近 0.2 s 窗口的首尾位移/转角计算线速度 < 1 mm/s、角速度 < 0.01 rad/s，同时窗口位置包络 < 0.5 mm、姿态包络 < 0.5°；窗口未满不判定停稳。

未超拍时沿用绝对单调 deadline，不补发积压点。若本拍结束时 `now > deadline` 且未触发停机，则把当前拍基准重置为 `now`，下一拍 deadline 为 `now+dt`，避免微小超拍沿绝对时刻表累加后误停。连续循环内的观测间隔、单次状态/力读取、伺服计算、`servoL` 周期和 deadline 超时均采用同一套双层护栏：单拍超过 30 ms 立即停止；落在 20–30 ms 时分别记入 `interval_warn_count` / `read_warn_count` / `compute_warn_count` / `cycle_warn_count` / `deadline_warn_count` 并继续，连续 2 拍超过 20 ms 立即停止。进入第一次 `alignment_check` 前、完成 active TCP / IK / FK 查询后进入第二次 `alignment_check` 前，以及 `moveJ` 返回后进入 `alignment` 循环前，重置间隔计时；这些切换首拍仍检查力帧龄 30 ms 和 3.5 N 急停。`servo` 首拍不重置间隔计时。进入伺服主循环前关闭 GC，退出时恢复。力帧龄 30 ms 保持不变；
总伺服时间预算默认 `duration/speed_scale*5+30 s`，SDK 内部卡死仍无法由 Python 可靠打断。
Python 注入 RunnerConfig 可设置预算/预检残余阈值；CLI 不暴露绕过保护的开关。

### 输出与离线使用

`force_loop_trace.csv` 记录阶段、各时间戳/帧龄、原始/SI/补偿力、Fn/Ft、目标/偏移/进给比、
虚拟时间、实际/请求/已发 TCP、关节、限幅和故障。缺失/非法观测使用空字段或 JSON null，
不伪造零力。CSV 通过有界队列异步落盘，队列满/写线程异常要求停机。

`run_summary.json` 记录 completed/rejected/E_STOP/interrupted/fault、主原因、清理错误、
停止确认、运动发送与虚拟进度、峰值力/帧龄、周期/频率、配置及输入指纹。
异常/Space 后先 emergency_stop，再独立尝试 disconnect，最后 sensor.stop、关闭键盘与日志。
任一清理失败都会保留错误；停止未确认不得报告正常完成。正常返回 0，其余返回 2。
磁盘损坏时仍先落实硬件清理；无法保存 summary 会明确抛出错误，无法保证文件完整。

Python API：RealForceRunner 的 transport/sensor/trajectory/compensator/guard/core/keyboard/
clock/wait/logger_factory 均可注入；每个 runner 只允许 run 一次，故障后无自动复位或续跑。
mock_mode 仅是测试依赖明确标记，命令行无此选项。

第 1、2、3 步及既有相关契约的完整离线命令：

```bash
python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_ros1_hardware tests.test_keyboard_hardware -v
```
## 真机网络与 IP 配置清单

| 设备 / 网卡 | IP 地址 | 子网掩码 | 端口 / 备注 |
| :--- | :--- | :--- | :--- |
| **UR7e 机械臂控制器** | `192.168.0.14` | `255.255.255.0` | 静态 IP；MAC `00:30:d6:44:1a:f6`；开放端口 `29999`、`30001–30004`（RTDE） |
| **Linux 开发机 — 机器人网口（`enp5s0`）** | `192.168.0.41` | `255.255.255.0` | 直连 UR7e；示教器里的 `Host IP` 填此地址 |
| **坤为六维力传感器（KWR75A）** | `192.168.50.25` | `255.255.255.0` | TCP 端口 `5152`；启动 `48 AA 0D 0A`、停止 `43 AA 0D 0A`、每帧 28 字节 |
| **Linux 开发机 — 传感器网口（`enx00e04c680908`）** | `192.168.50.26` | `255.255.255.0` | USB 转网口，直连坤为采集盒 |
| **Linux 开发机 — 无线网** | `10.181.159.58` | — | 仅日常联网，不走控制流量 |
| **Windows 采集机 — 以太网 2** | `192.168.50.100` | `255.255.255.0` | 仅在 Windows 机接坤为传感器做采集时使用 |

### 环境与踩坑备注
- **已有 `ur_rtde` 的 Python 路径**：`/home/sjtu/robot_eye/control/.venv/bin/python`
- **不要使用的地址**：`192.168.56.1`（此前示教器 Hostname 填错的旧地址，不在 `192.168.0.x` 网段）
- **双网段说明**：UR7e 走 `192.168.0.x`（`enp5s0`），坤为传感器走 `192.168.50.x`（`enx00e04c680908`），两条链路相互独立。
