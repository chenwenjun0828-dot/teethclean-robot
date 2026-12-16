# UR7e 离线力控核心

本目录只依赖标准库和 NumPy，不导入 MuJoCo、Open3D 或 ROS；无机器人执行入口。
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
速度不超过 2 mm/s、加速度 0.05 m/s²、偏移不超过 ±3 mm；碰到偏移界时速度归零。
本核心不维护虚拟时钟：调用方按 `t += result['feed_scale'] * dt` 推进名义轨迹。

切向力 0.5–1.5 N 和合力 1.8–2.5 N 分别降速，取较小缩放。
切向力达到 1.5 N 持续 0.2 s，或合力达到 2.5 N，进入 `SOFT_UNLOAD` 并暂停进给，
将目标平滑降到 0.4 N。低切向力（<0.5 N）和低合力（<2 N）稳定 0.2 s，
且卸载渐变已完成后，平滑恢复目标和进给；再次遇阻中断恢复。恢复完成返回 `NORMAL`。
这些新增切向力阈值是经方案批准的离线候选值，尚无真机整定结果。

## 传感器与安全护栏

`from control.hardware import KunweiForceSensor`。构造不联网；只有显式 `start()` 连接
默认 `192.168.50.25:5152`。`stop()` 关闭连接和接收线程，可重复调用。
已启动时再次 start 抛出 RuntimeError；断流不自动重连，必须 stop 后重新 start。

`get_latest_sample()` 返回 None 或
`{'wrench': numpy_array_of_six_channels, 'timestamp_monotonic_s': float}`；
`get_latest_force()` 返回六轴数组副本或 None。`last_error` 提供接收/连接异常，`running`
报告线程状态。断开不刷新旧时间戳，stop/restart 清空旧样本。
28 字节协议使用 `48 AA` 帧头、24 字节 `<ffffff` 载荷和 `0D 0A` 帧尾；无独立 CRC。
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
最多等待 5 s，再 stopScript、断开控制/接收接口。失败仍尝试所有清理，抛 stop_unconfirmed。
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
  --mount-rotation-json MOUNT_ROTATION.json \
  --tcp-in-flange-json TCP_ROTATION.json \
  --poses 8 --out outputs/new_calibration/gravity_calib.json
```

CONFIRMED_SCALE 是经过确认的设备单位→N 的正系数；若原始输出已是 N，填 1。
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
