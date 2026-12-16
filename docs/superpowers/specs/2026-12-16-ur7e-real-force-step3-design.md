# UR7e 真机力控第 3 步：125 Hz 主循环与离线闭环验收

- 状态：已批准，实施完成（离线验收）
- 日期：2026-12-16
- 基线：`wyh-real-force`，第 2 步提交 `d4f82d4`；已跟踪文件干净，7641 个 `assets/contact/` 未跟踪文件原样保留。

## 目标、现状与范围

实现 `RealForceRunner` 和 CLI，组织启动检查、人工启动、低速起点对齐、力闭环、统一停机及日志。开发与验收仅使用注入的 mock transport/sensor/keyboard/clock，不在本次工作中连接或移动实机。

调查确认：

- `KeyboardControl` 已具备 arm/start_requested/stop_reason 和上下文清理，直接复用，不修改它。
- 第 1 步 AdmittanceConfig 当前拒绝目标 0，现有 M/B 导纳无弹性项，外力归零后只停止速度，不能保证偏移回零。
- 第 1 步实现是已验收的离线候选核心，仍未与 wyh 已验证仿真策略做等价迁移。保持其非零目标分支，不重写已经验证的仿真算法，不将本次 mock 通过表述为仿真/真机接触验收。
- TrajectoryLoader 的完整导出 TCP 在 planning_world，UR servoL 在 robot base；轨迹没有牙面法向，精简交付轨迹还缺 TCP。
- 切片边界/抬升 TCP 与原 q 的 FK 可能不同，不能直接用源轨迹 q 首点进入抬升后的 servoL。
- transport.move_j 是异步接受请求，必须由 runner 持续监测并确认到位，不能把 True 当到位。

新增：`control/real_force/run_real_force.py`（配置、编排与 CLI）、`loop_logging.py`（CSV/summary IO）、`tests/test_real_force_loop.py`。
定向修改：`admittance_core.py` 增加明确的零目标空中模式；`ur_rtde_transport.py` 增加只查询的 FK/IK/TCP-offset 公开适配；real_force README/导出；必要的现有核心测试仅补充零目标边界，保留原有非零目标断言。
禁止改动 employment、旧 ur7e_saved_trajectory_executor、planning、导出实现、硬件键盘、依赖和正式配置；不暂存/提交 assets/contact。real_force 无 MuJoCo/Open3D/rospy，RTDE 延迟导入。

## CLI 与输入契约

支持请求中的全部参数及默认值：robot-ip、sensor-ip=192.168.50.25、sensor-port=5152、trajectory、gravity-calib、out、rate-hz=125、target-force-n=0、emergency-force-n=3.5、air-lift-m=0、t-start/t-end、speed-scale=.25、keyboard。

默认 dt=0.008 s；校验所有数值有限，rate-hz 对应 dt 不超过核心 20 ms 上限，speed-scale 在 (0,1]，目标力为 0 或正值且满足既有卸载/急停阈值关系，抬升非负，截段区间有效。无 TCP 的关节精简 JSON 在本 runner 中明确拒绝，不能仅因它可做离线关节采样就驱动 servoL。

为避免猜测坐标、单位和法向，另需显式 `--execution-config` JSON（由现场填写，测试使用 tempfile 合成，不新增正式默认资产），包括：

- `T_base_planning_world`：world→base 的 4×4 刚体变换（m）；原数据已有明确 base 参考时必须明确声明，不默认等于单位阵。
- `R_flange_tcp`：当前已标定 TCP→flange 旋转；sensor→flange 旋转来自 gravity-calib。并核对控制器当前 TCP offset 与现场声明一致，不自动修改 active TCP。
- `force_scale_to_n` 和 `torque_scale_to_nm`：六轴原始设备单位换算，不能把力尺度直接套到力矩。三维外力补偿不声称力矩已补偿。
- 空中模式的显式 `normal_base`（有限单位向量）；接触模式为带原轨迹时间的 `normal_reference`（来自已有感知参考，注明来源、坐标系和时间对应），不从 TCP 轴猜牙面法向，也不重新拟合感知曲线。法向缺失、翻转、不连续或时间覆盖不足时拒绝。
- `lift_direction_base`：当 air-lift-m>0 必填且为单位向量，经现场确认的安全方向；抬升在 runner 中施加一次，不再给 TrajectoryLoader 额外 z_offset。非零目标接触模式要求 air-lift-m=0。
- 绑定输入轨迹/标定字节 SHA256、TCP/坐标标定与进场路径现场审核依据及适用模式。源文件已有 simulation_only、robot_execution_allowed=false 或 execution_ready=false 等限制时保留并拒绝真实运动，外部配置不能把限制覆写成通过。来源信息不足时拒绝 CLI 实机执行；mock 测试的批准样本明确标为合成测试数据。

这些输入是当前执行链缺失的真实契约，不通过默认单位阵、默认工具轴或改旧导出文件补齐。仅建立新链的受保护执行入口，不授予现有禁止真机轨迹新的执行资格。

## 零目标空中模式与非零目标模式

非零目标复用当前 RealAdmittanceCore，保留已有滤波、限速/限加速度、软卸载及 feed_scale；本步不替换成另一套接触恢复算法。

目标为 0 时显式进入 AIR 状态模式：不启用正接触目标/0.4 N 卸载目标，不触发向内寻找接触。为满足“撤力后回位”，在同一核心加入只对 AIR 生效的可配置回位刚度 `air_return_stiffness_N_m=300`：

`M*x_ddot + B*x_dot + K_air*x = F_normal`。

这是本方案新增的**空中回位行为**，不能称为 wyh 已验证接触算法。继续使用现有 M=5 kg、B=300 N·s/m、滤波与速度/加速度/±3 mm 边界；离散积分先扣除弹性力再沿用现有导纳更新。K>0，目标 0 配置不再要求 unload_target<target，但只在 AIR 分支豁免该关系。AIR 不把有效目标渐变成正值，初始 engage 无扰；feed_scale 仍按载荷降速，超力最终由独立护栏停机。

拟定空中验收：零输入保持零偏移；正法向力脉冲向外退让；撤力后 8 s 内回到 |offset|<0.02 mm，不越过原点超过 0.02 mm，速度/加速度/位移边界不变。接触测试断言保持原样。若开发者不批准新增空中刚度，则需要调整“撤力回位”验收，不能仅把现有核心目标设为 0 后宣称已满足。

## Runner 生命周期与主循环

依赖注入覆盖 transport、sensor、compensator、core、guard、trajectory、keyboard、monotonic clock 和 wait；CLI 组装真实对象，构造/--help 不联网。每个 runner 为单次实验，不自动复位 guard/transport 的急停锁存。

1. **离线准备**：检查来源、配置、坐标、法向、时间片和输出新目录；失败不连接设备。准备 CSV/summary 记录器，避免硬件运动后才发现输出路径不可写。
2. **连接与预检**：启用键盘监听（若请求），连接 transport、启动 sensor。最多等 3 s 首帧；持续 0.5 s 新鲜样本，默认无载残余合力阈值 0.2 N，要求关节静止且补偿后未滤波外力在阈值内。raw 合力与未滤波补偿合力先过 3.5 N 护栏，不能用低通/死区掩盖冲击。滤波状态在预检结束显式重置。
3. **等待 S**：KeyboardControl.arm 后等待 start_requested；期间持续监测力/状态、超时与 stop_reason，空格、EOF、监听失败都终止。无 keyboard 时预检通过后进入对齐；S 后重新核对预检条件，不能沿用等待前的旧样本。
4. **起点对齐**：把截段首 TCP 转成 base 并施加 lift。用 transport 查询当前 active TCP 下的 IK，以源 q 为 qnear；用显式 active TCP offset 的 FK 复核解。无解、与 qnear 的单关节差 >0.2 rad、FK 位置误差>0.5 mm/姿态误差>0.5°拒绝，避免跳到其他关节分支。不重用抬升前/截段前 q。
   随后异步 moveJ(speed=.1, accel=.2)，持续监测力、新鲜反馈、键盘、路径审核限定的最大进场行程和 30 s 超时。确认 q 误差<.01 rad、TCP 位置<.5 mm/姿态<.5°，关节速度<.01 rad/s 持续 .2 s 后方可进入伺服。moveJ 不是直线安全路径证明；其许可路径/距离必须由现场审核，0.3 mm 单拍位置限幅只约束后续 servoL 请求。
5. **无扰接管**：以当前实际 TCP 与首个名义 TCP 的法向偏差初始化 core；如果横向误差或法向偏差超过允许起点误差，拒绝接管。保存上一条实际发送命令，首拍不能跳到未到达的名义位置。
6. **每拍执行**：先检查 keyboard.stop_reason；读 q/dq/TCP/robot timestamp、最新六轴帧；验证时间戳、全部六轴有限性及 sample_age；按 `R_base_sensor=R_base_tcp @ R_flange_tcp.T @ R_flange_sensor` 计算未滤波补偿力，再过 SafetyGuard 的反馈检查。之后按新帧更新可选低通/死区（相同帧不重复推进滤波状态），沿当前 base 法向分解 Fn/Ft，调用 core.step。
7. **候选命令与提交**：在当前虚拟时间采样名义 TCP，变换到 base，叠加全局 lift 和 n_base*offset。用上一条已发送命令再次过 guard，限制法向增量和最终笛卡尔增量范数到 0.3 mm；增加独立每拍姿态角增量上限 .5°，禁止位置相近但旋转跳变的命令。四元数→旋转向量采用连续分支，避免 ±π 表示切换造成跳变。调用 servoL 前再检查键盘/样本年龄；接受成功后才更新 committed command 和虚拟时间。
   若请求需要位置限幅，本拍暂停名义时钟，按实际已发送偏移回写核心连续状态，不能让内部偏移/速度积累到未发送值；通过核心公开同步方法实现，不跨模块修改私有字段。连续限幅或无时钟进度超过 5 s 停机，不能无限追赶。
8. **虚拟时间与节拍**：`t_next=min(end,t+dt*speed_scale*feed_scale)`；末端必须实际下发且确认到位/停稳才能 completed。以单调时钟绝对 deadline 等待下一拍，不补发积压点、不使用墙钟跳过轨迹。实测拍间隔>20 ms、机器人时间戳回退/超过30 ms不更新、SDK调用超预算或剩余总运行预算耗尽时停机。速度默认 .25；run budget 默认 `duration/speed_scale*5+30 s`，可配置，记录超期和实际频率，125 Hz 是目标调度率而非硬实时保证。

## 护栏、退出与日志

任一 raw SI 合力或**未滤波**补偿合力 >emergency-force-n 默认 3.5 N，帧龄>30 ms、缺失或 NaN/Inf、键盘空格，均立即走软件 E_STOP，不再发送运动请求；再逐项清理。原始力包含重力，若负载导致原始合力已超阈值，预检失败，本方案不通过放宽/绕过 raw 保护解决。

try/finally 覆盖连接失败、预检失败、等待 S、moveJ、servo、完成、Ctrl+C、日志异常：先调用 transport.emergency_stop(reason)，再独立尝试 disconnect（即使停止调用失败），最后 sensor.stop；键盘上下文最终恢复 TTY。各清理步骤失败不能阻止后续步骤；保留主异常及清理错误。只有 disconnect 明确确认停止才能记录 stop_confirmed；停止失败不得报告正常完成，也不自动复位/重试执行。

输出新目录：

- `force_loop_trace.csv`：阶段、monotonic/robot/sample 时间、帧龄、raw 原单位/SI 力、未滤波/滤波补偿 base 力、Fn/Ft、目标、core/实际发送 offset、feed_scale、虚拟时间、实际/目标 TCP、q/dq、限幅和超期标志、故障原因；故障拍即使未发点也记录。
- `run_summary.json`：completed / rejected / E_STOP / interrupted / fault 状态，主原因/清理错误、stop_confirmed、运动发送标志、峰值力/帧龄、虚拟进度、周期统计、配置及来源哈希、AIR/接触模式与 validation_scope=mock_or_hardware_run。JSON 的缺失/NaN 用 null 加原因表示，不伪造零值；写盘失败明确返回错误。

记录器单独负责 IO，伺服周期仅向有界队列写记录，由工作线程落盘；队列溢出或写线程故障要求停机，不无限缓存。退出先落实停机、停止传感器，再排空/关闭日志并原子保存 summary；日志磁盘故障不能保证文件完整，必须如实报告。已有目录拒绝覆盖。成功返回 0，拒绝/急停/异常返回非零，summary 区分原因。

## 传输/核心接口补充

transport 仅增加查询 `inverse_kinematics(pose_6d,qnear)`、`forward_kinematics(q,active_tcp)`、`read_tcp_offset()`（lazy SDK、mock 可注入）；不新增规划器，不自动 setTcp。官方 [ur_rtde 控制接口声明](https://gitlab.com/sdurobotics/ur_rtde/-/blob/master/include/ur_rtde/rtde_control_interface.h) 提示 FK(q) 不显式传 TCP 时可能使用零 TCP，因此查询必须带已核验 active offset。第 2 步的读状态、运动、停止契约保持兼容。

core 仅新增 AIR 配置/分支及公开 `sync_committed_offset(offset_m,velocity_m_s)`，用于限幅反馈；校验有限性与原有边界。接触数学/恢复策略保持基线行为，原有测试继续通过。新增 AIR 刚度与进场/完成/超时阈值均在本方案中审核，不藏在入口里。

## 验证与实施步骤

1. 实现最小公开查询与 AIR/同步扩展，补充单测并保留原有 93 项回归；不实施仿真策略替换。
2. 实现可注入 runner 生命周期和独立记录器；先跑 mock 端到端，再组装 CLI。
3. tests/test_real_force_loop.py 使用确定时钟和能响应命令/力输入的模拟运动状态，不用真实 sleep、网络或正式资产；至少覆盖用户指定的零力完成/脉冲回位/超力/断流/Space 五项。
4. 补充 S 前零运动、等待与对齐期间急停、持续新反馈到位、抬升 IK 失败/跳支/FK不符拒绝、非单位世界变换及安装旋转、缺 TCP/法向/单位/来源限制拒绝、raw 与补偿力冲击不被滤波掩盖、单拍硬限幅与时钟冻结、末端确实下发、deadline/停滞预算、主/清理/落盘异常后资源关闭；所有失败后无新的运动指令。
5. 运行 `python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_ros1_hardware -v`；隔离子进程屏蔽 rtde_control/rtde_receive/mujoco/open3d/rospy 后验证导入、--help 与完整 mock 闭环。静态检查禁止依赖及 `git diff --check`，检查未跟踪资产与保护路径。
6. 更新 README、方案验收记录，全部离线测试通过后定向提交到 wyh-real-force。不把 mock 通过推广成真实牙面接触、完整避碰、动力学或 125 Hz 硬实时验收。

## 风险、回退与审核

主要风险为真实安装/法向/单位与轨迹来源缺失、抬升后运动学不一致、Python/SDK/磁盘阻塞、目前接触核心尚未与 wyh 验证实现等价。方案通过显式输入、查询复核、独立保护和可判定失败处理，但不能代替现场碰撞/停止距离及原算法迁移验收。

回退仅撤回本步新增文件和批准的 real_force 定向修改，保留 d4f82d4、第 1 步提交、资产和运行日志；不全局 clean/reset。

审核记录：2026-12-16，本会话开发者明确“批准 `docs/superpowers/specs/2026-12-16-ur7e-real-force-step3-design.md` 第 3 步设计方案”，并逐项同意 AIR 300 N/m 回位刚度、显式坐标/单位/法向/抬升配置、IK+FK 核验后 moveJ 并确认停稳再 servoL；同时授权全量离线回归通过后提交到 wyh-real-force。全部实现按该范围开展，未扩大为原仿真接触算法重写。


## 实施与验证记录（2026-12-16）

- 新增 run_real_force.py、loop_logging.py、tests/test_real_force_loop.py；定向更新 admittance_core.py 的 AIR/公开同步接口、ur_rtde_transport.py 的三个查询适配、包导出和 README。非零目标接触分支沿用基线，原 30 项核心断言未修改。
- 命令：`python -m unittest tests.test_real_force_core tests.test_real_force_transport_gravity tests.test_real_force_loop tests.test_ros1_hardware tests.test_keyboard_hardware -q`。
- **164 项全部通过**：第 1 步 30、第 2 步 36、第 3 步 45、ROS 契约 27、键盘契约 26。没有用缺依赖跳过条目充当通过。
- 新闭环测试覆盖零力完成/末端实际发送及持久化；正法向脉冲退让与撤力后 8 s 内偏移 <0.02 mm；超 3.5 N、30 ms 断流、Space 触发停止并清理；滤波前冲击与 raw 重力合力限制不被绕过。
- 补充 S 前不运动、对齐期停止、截段/抬升 IK+FK/分支/TCP 校验、非平凡坐标/设备尺度、源禁令/指纹/缺 TCP/法向拒绝、单拍限幅冻结时间、±pi 轴角连续、末端真实反馈、超时/SDK失败、停止/磁盘/队列/summary 异常及单次生命周期。
- SDK 发点失败时区分 attempted 和 accepted：尝试后异常视为运动结果不确定，报告 fault、锁存停止并清理，不能报告“未运动拒绝”。未观测到力的拒绝运行以 null 记录峰值，不伪造 0 N。
- 隔离子进程阻断 rtde_control/rtde_receive/mujoco/open3d/rospy 后，完整零力 mock 闭环及 CLI --help 通过；静态禁止依赖检查通过。
- 使用 GravityCompensator 的无滤波实例执行硬保护前补偿，滤波实例仅在新帧时更新；不在 runner 内复制重力公式。
- 环境：Python 3.11.3，NumPy 1.24.3，SciPy 1.10.1；无依赖安装或升级，SciPy 为项目已有依赖。所有数据位于测试系统临时目录，无真实网络或机器人运动。
- 提交前执行 git diff --check/定向暂存核验；employment、旧执行器、planning、ros_export 和原键盘实现无差异；assets/contact 的 7641 个未跟踪文件保持原样且不暂存。
- 无设计策略偏离。节点法向连续性门限取 15°，末端根据观测 TCP 速度 <1 mm/s、角速度 <0.01 rad/s 及关节速度 <0.01 rad/s 持续 0.2 s 确认停稳；具体字段、阈值及 SDK 阻塞限制已写入 README。
- 本结果仅覆盖所列离线回归，不宣称整个项目的 MuJoCo 仿真套件、实机 125 Hz 性能、碰撞/动力学或原仿真算法等价性已验收。
