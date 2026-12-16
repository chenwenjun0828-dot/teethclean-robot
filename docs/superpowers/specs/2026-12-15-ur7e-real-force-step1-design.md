# UR7e 真机力控迁移第 1 步：驱动、纯数学核心与离线自检

- 状态：已批准，实施完成（离线验收）
- 日期：2026-12-15

## 问题与目标

在独立分支中建立后续 ur_rtde 接入所需的传感器读取、导纳、指令护栏和离线轨迹采样能力。本步不提供机器人执行入口，不连接实际传感器或机器人，不改变现有仿真、规划和 ROS 导出行为。

调查证据：

- 当前分支 `cwj`，HEAD 为 `1b10702`；已跟踪文件无修改。
- 工作区有 7641 个未跟踪文件，均在 `assets/contact/`，并非可忽略的缓存。原样保留，不加入本次提交；切分支前需开发者明确允许保留这些资产继续。
- `git log --all --oneline -- control/hardware/kunwei.py` 无结果；现有远端跟踪分支没有 `origin/wyh-multimodal`。此结论限于当前本地 refs，尚未联网更新远端。
- `wyh:control/force/compliance.py` 依赖 MuJoCo，不能直接导入；可参考其中质量 5 kg、阻尼 300 N·s/m、滤波 5 ms、目标渐变 0.4 s、最大法向速度 2 mm/s、加速度 0.05 m/s²、总偏移 3 mm。
- `stall_recovery.py` 参考值含合力软阈值 2.5 N、卸载目标 0.4 N、低载稳定时间 0.2 s；其网格和切向位置误差策略不迁入本模块。
- `ros_export.py` 导出 `points[].time_from_start/positions/velocities/accelerations/tcp_pose`，TCP 为 planning_world 中的 `[x,y,z,qx,qy,qz,qw]`，位置 m、关节 rad、时间 s。
- 抽查 `control/employment/2026_11_16/trajectory.json` 与 `2026_12_01/standoff_0mm/trajectory.json`：只有关节数据，没有 `tcp_pose`。不能凭关节角或文件名推测 TCP。
- 当前根目录无 `.venv`；系统 Python 可导入 NumPy 1.24.3。实施时优先再次检查项目环境，不安装或升级依赖。

## 范围与文件

新增：

- `control/hardware/kunwei.py`
- `control/real_force/__init__.py`
- `control/real_force/admittance_core.py`
- `control/real_force/safety_guard.py`
- `control/real_force/trajectory_loader.py`
- `control/real_force/README.md`（接口、坐标/单位及离线入口）
- `tests/test_real_force_core.py`

修改：仅 `control/hardware/__init__.py` 增加驱动导出。

禁止修改 `control/employment/`、任何 `ur7e_saved_trajectory_executor.py`、planning、导出实现、正式输入、依赖和运行配置。`control/real_force/` 仅使用标准库、NumPy，必要时使用已有 SciPy；不得直接或间接依赖 MuJoCo/Open3D/rospy。没有实机通信循环，安全护栏在本步提供可测试的前置检查 API，后续每次发送必须调用。

## 设计

### 分支与驱动

解决现有未跟踪资产的工作区前置条件后执行 `git checkout -b wyh-real-force cwj`。不自动清理、暂存或提交现有资产；本步默认不提交 Git commit。

优先复用可核验的历史驱动；当前 refs 无文件时新建 `KunweiForceSensor(ip='192.168.50.25', port=5152)`。导入和构造不联网，只有显式 `start()` 建立 TCP、设置 TCP_NODELAY 并发送 `48 AA 0D 0A`；`stop()` 发送 `43 AA 0D 0A`，关闭 socket 并有界等待守护线程退出。连接/读取均有超时；断开后不伪造新样本、不自动重连。

线程安全地保存六轴原始数值与接收完整有效帧时的 `time.monotonic()`；读取返回副本，未收到帧时返回 None。`get_latest_force()` 返回六轴数组；`get_latest_sample()` 返回包含 `wrench` 和 `timestamp_monotonic_s` 的样本。停止/重新启动清空旧样本，异常状态可查询。

28 字节滑动缓冲区依开发者补充的实机协议同步：`[0:2] = 48 AA`，`[2:26]` 用 `<ffffff` 解码，`[26:28] = 0D 0A`，无独立 CRC。尾部不符跳过 2 字节继续搜索；不足 28 字节等待下次 recv；覆盖半包、粘包、前导垃圾和错帧恢复。原始单位和轴向保留，不猜测 kgf/N 或力矩单位；SI 转换、重力补偿与坐标变换不属于本步。

### RealAdmittanceCore

输入 `normal_force_N` 为沿牙面外法向的有符号补偿力，`tangent_force_N >= 0` 为切向力幅值；输出 `offset_m > 0` 表示沿外法向退让。由调用方提供经过单位/坐标转换的力，不在数学核心内猜测传感器方向。

- `reset()` 清空偏移、速度、滤波和状态。
- `engage_bumpless(normal_force_N, offset_m=0, velocity_m_s=0)` 以当前连续位置/速度初始化，滤波值和有效目标设为当前法向载荷，随后按五次 smoothstep 在 0.4 s 内渐变到名义 1 N；切换调用本身不改变位置。拒绝不合法或超边界状态。
- `step(normal_force_N, tangent_force_N, dt)` 用一阶力滤波和 `M*dv/dt+B*v=Fn-Ftarget` 更新法向偏移；使用参考质量/阻尼，速度、加速度和总偏移限制及饱和抗积分累积。所有参数集中在本模块配置对象中，输入非有限值或 `dt` 不在 `(0, 0.02] s` 时拒绝更新。
- 返回 `offset_m/feed_scale/state`，另返回有效目标用于验收。状态为 `NORMAL` 或 `SOFT_UNLOAD`。
- 拟定切向降速区间为 0.5–1.5 N，线性降低虚拟时钟速度到 0；合力 1.8–2.5 N 同样渐降，取两者较小值。切向力达到 1.5 N 持续 0.2 s 或合力达到 2.5 N 时进入软卸载，暂停进给，目标在 0.4 s 内平滑降到 0.4 N。
- 切向力低于 0.5 N 且合力低于 2 N 持续 0.2 s 后平滑恢复名义目标与进给；再遇阻中断恢复。以上切向力阈值是本方案新增离线候选参数，不能宣称为仿真已验证参数，也不构成实机整定结论。

### SafetyGuard

提供统一 `check_and_limit(...)`，接收原始/补偿后的 SI 六轴 wrench、样本年龄、上一次实际发送的偏移/笛卡尔位置及本次请求；输出状态、原因及受限指令。检查力向量范数只取前三轴，不能将 N·m 与 N 合并。

- 原始或补偿后合力严格大于默认 3.5 N：锁存 `E_STOP`。
- `sample_age_s > 0.03`、负年龄、缺样本或任意输入含 NaN/Inf：锁存 `E_STOP`。
- 对法向增量及最终笛卡尔位移向量范数分别施加 0.0003 m 硬限幅；标量法向偏移与最终位置必须保持一致，采用同一缩放系数缩放整个请求增量。比较基准由调用方传入上一条已发送指令，不能使用未发送请求累计漂移。
- 急停返回上一条指令和禁止发送标志，不再允许后续正常样本自动解锁；显式 reset 仅供独立新实验使用。本步 E_STOP 是软件决策，不声称已经触发实体急停。

### 轨迹加载器

支持指定 JSON 文件或含 `trajectory.json` 的目录，包括任意 `standoff_*mm/` 路径；不按目录名自动施加离面偏移。校验至少两个点、六个唯一关节名、有限值、严格递增时钟和数组形状。

`sample(t, interpolation='linear'|'quintic')` 返回关节 rad、TCP（若存在）及时间。线性模式插值关节/位置；五次模式有 q/dq/ddq 时复用现有纯 NumPy `trajectory_contract.quintic/evaluate`，没有导数时明确采用零端点导数的五次 smoothstep。TCP 平移使用相应归一化进度，姿态使用四元数最短弧插值并归一化，不逐分量线性插值旋转向量。不包装关节角。

完整格式检查已有单位/参考系声明；精简关节格式按其既有 rad/s 契约读取，缺 TCP 时返回 `tcp_pose=None`、可用于关节离线采样；请求 TCP 抬升时明确拒绝，不能虚构 FK 或修改源文件。

`slice(start_s, end_s)` 校验闭区间、保留插值边界及内部点，子段时间归零并保留来源时间映射，保证子段采样等于原曲线对应时间采样，不能因截断重新设零边界速度而改变曲线。

`z_offset_m` 默认 0，叠加在文件声明的 TCP 参考系 +Z（完整导出为 planning_world），不将其等同机器人 base +Z，不改变关节角或姿态。缺少 TCP 时拒绝非零抬升。本功能仅供离线名义位姿测试；偏移后与原关节角不再满足 FK，后续 RTDE 执行必须重新解决运动学及安全校验。

## 选择依据、兼容性与风险

保留仿真中独立可复用的导纳方程和渐变思路，不复制 MuJoCo 观测器、网格编号或切向位置误差恢复算法。新增切向力策略明确提交审核。只新增隔离能力，无旧入口调用变化；轨迹加载不颁发执行就绪状态，不绕过原有来源指纹和安全门槛。

主要风险是传感器帧格式/单位尚待核实、新阈值未经实机整定，以及抬升 TCP 与原关节角不一致。离线通过仅代表数学和接口行为，不代表几何可达、碰撞、动力学或真机接触验收。

## 实施步骤

1. 取得本方案批准、现有未跟踪资产处理意见及可确认的传感器帧结构；切换独立分支。
2. 接入驱动并完成仅 socket mock 的分帧/生命周期测试。
3. 分别实现导纳、护栏、轨迹采样与接口文档，保持模块独立。
4. 运行离线测试和相关既有纯数学契约回归，检查禁止依赖及保护路径差异。

## 验证与验收

`python -m unittest tests.test_real_force_core -v` 覆盖：超目标力向外退让；engage 无位置跳变；切向遇阻降速；卸载/恢复目标平滑且时钟范围合法；原始/补偿任一超 3.5 N 急停及锁存；30 ms 边界与超时；缺样本、NaN/Inf；法向与三维对角位移硬限幅；线性/五次插值、四元数符号等价、子段边界等价及 +Z 抬升；无 TCP 明确行为；非法轨迹拒绝；驱动半包/粘包/断流与 start/stop。

用隔离子进程禁止加载 mujoco/open3d/rospy 后导入新模块并采样验证，确保无间接依赖。测试使用 mock socket 与 tempfile，不联系真实设备。

执行 `git diff --check`；与 `cwj` 比较，确认 employment、已有执行脚本、planning 和导出实现无变化。验收报告列出实际命令、通过数量和环境限制；不因缺依赖而虚报完整回归通过。

## 回退方式

尚未提交时，仅撤回本任务新增实现和 hardware 导出项；提交后使用定向 revert。保留方案审核记录及原有 `assets/contact/`，不使用全局 clean/reset，不覆盖已有输出或输入。

## 审核记录

2026-12-15，本会话负责本次任务的开发者明确回复：“批准 `docs/superpowers/specs/2026-12-15-ur7e-real-force-step1-design.md` 方案，请按方案立即开始实施第 1 步。”
同时批准保留 `assets/contact/` 全部未跟踪资产直接建分支，明确禁止删除或 git add；指定直接新建驱动，补充完整帧结构，并确认缺 TCP 时拒绝抬升。
参考文件为 `/home/wangyahong/robot_clean/force_control/kunwei_sensor.py`，仅作为协议实现依据读取，未执行、修改或引入依赖。

## 实施与验证记录

- 已创建并切换 `wyh-real-force`，基于 `cwj` 的 `1b10702`；未 Git commit，未暂存资产。
- 按上述文件范围实现；未修改规划、导出、employment 或旧轨迹执行脚本。
- `python -m unittest tests.test_real_force_core -v`：30 项全部通过，含禁用 mujoco/open3d/rospy 导入的隔离子进程。
- `python -m unittest tests.test_ros1_hardware tests.test_hardware_backend -q`：ROS 契约 27 项通过，hardware_backend 测试模块因系统环境未安装 mujoco 而无法导入（1 项模块导入错误）。未修改依赖或将其作为通过报告。
- 系统解释器 `/home/wangyahong/anaconda3/bin/python`，Python 3.11，NumPy 1.24.3；根目录无项目虚拟环境。
- `git diff --check` 通过；仅接口离线自检，无实际传感器通信、机器人运动或仿真验收。
- 与方案无算法/接口范围差异。实现额外保留跨 recv 的单字节帧头，以覆盖 TCP 任意分包；非有限力帧如实发布，由 SafetyGuard 拒绝，避免掩盖故障。

### 2026-12-16 第 1 步验收与提交

开发者明确“第 1 步验收通过”，要求在 `wyh-real-force` 定向提交本步文件，禁止暂存 `assets/contact/`。
提交前复验 `python -m unittest tests.test_real_force_core tests.test_ros1_hardware -q`：57 项通过。
保留已说明的限制：当前 RealAdmittanceCore 是第 1 步方案中的离线实现，尚未与 `wyh` 的已验证仿真控制器做等价性验收；原导纳的接近速度约束、基于切向位置误差/载荷趋势的恢复及卸载预算尚未完整迁入。后续沿用原算法的要求持续有效，第 2 步传输与补偿工作不扩大为力控策略改写。
